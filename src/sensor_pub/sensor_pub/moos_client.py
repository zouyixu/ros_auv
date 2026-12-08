# ============================================================
# 1. MOOS V10 通信协议
# ============================================================

from socket import socket
import threading
import struct
import time


MOOS_PROTOCOL = b"ELKS CAN'T DANCE 2/8/10".ljust(32, b"\0")
MAX_PACKET_SIZE = 64 * 1024 * 1024

def pack_string(value):
    data = value.encode("utf-8")
    return struct.pack("<i", len(data)) + data


def pack_message(
    msg_type, key, value=0.0,
    source="", text="", data_type="D"
):
    body = b"".join([
        struct.pack("<i", 0),
        msg_type.encode("ascii"),
        data_type.encode("ascii"),
        pack_string(source),
        pack_string(""),
        pack_string(""),
        pack_string(key),
        struct.pack("<ddd", time.time(), value, -1.0),
        pack_string(text),
    ])

    return struct.pack("<i", len(body) + 4) + body


def pack_packet(messages):
    payload = b"".join(messages)
    return struct.pack(
        "<iiB", len(payload) + 9, len(messages), 0
    ) + payload


def read_exact(sock, size):
    chunks = bytearray()

    while len(chunks) < size:
        chunk = sock.recv(size - len(chunks))

        if not chunk:
            raise ConnectionError("MOOSDB disconnected")

        chunks.extend(chunk)

    return bytes(chunks)


def read_string(data, offset):
    size = struct.unpack_from("<i", data, offset)[0]
    offset += 4

    if size < 0 or offset + size > len(data):
        raise ValueError("Invalid MOOS string length")

    text = data[offset:offset + size].decode(
        "utf-8", errors="replace"
    )

    return text, offset + size


def read_packet(sock):
    header = read_exact(sock, 4)
    packet_size = struct.unpack("<i", header)[0]

    if not 9 <= packet_size <= MAX_PACKET_SIZE:
        raise ValueError("Invalid MOOS packet size")

    packet = header + read_exact(sock, packet_size - 4)

    message_count, compressed = struct.unpack_from(
        "<iB", packet, 4
    )

    if compressed:
        raise ValueError("Compressed packets unsupported")

    if message_count < 0:
        raise ValueError("Invalid message count")

    messages = []
    offset = 9

    for _ in range(message_count):
        message_size = struct.unpack_from(
            "<i", packet, offset
        )[0]

        end = offset + message_size

        if message_size < 54 or end > len(packet):
            raise ValueError("Invalid MOOS message size")

        msg_type = chr(packet[offset + 8])
        data_type = chr(packet[offset + 9])

        cursor = offset + 10

        for _ in range(3):
            _, cursor = read_string(packet, cursor)

        name, cursor = read_string(packet, cursor)

        timestamp, value, _ = struct.unpack_from(
            "<ddd", packet, cursor
        )

        text, cursor = read_string(packet, cursor + 24)

        if cursor != end:
            raise ValueError("Invalid MOOS message content")

        messages.append({
            "type": msg_type,
            "data_type": data_type,
            "name": name,
            "timestamp": timestamp,
            "value": value,
            "text": text,
        })

        offset = end

    return messages


def message_value(message):
    if message["data_type"] == "D":
        return float(message["value"])

    text = message["text"]

    try:
        return float(text)
    except (TypeError, ValueError):
        return text


# ============================================================
# 2. MOOS 客户端
# ============================================================
class MoosClient():
    def __init__(self, host, port, variables, client_name):
        self.host = host
        self.port = port
        self.client_name = client_name

        self.variables = variables

        self.values = {}
        self.lock = threading.Lock()

        self.running = False
        self.sock = None
        self.thread = None

    def exchange(self, messages):

        self.sock.sendall(pack_packet(messages))

        return read_packet(self.sock)

    def store(self, messages):

        with self.lock:

            for message in messages:

                name = message["name"]

                if name == "NAV_Depth":
                    name = "NAV_DEPTH"

                if name not in self.variables:
                    continue

                try:
                    value = message_value(message)

                    if isinstance(value, (int, float)):
                        self.values[name] = float(value)

                except (TypeError, ValueError):
                    continue

    def registration_messages(self):

        return [
            pack_message(
                "R",
                name,
                source=self.client_name
            )
            for name in self.variables
        ]

    def start(self):

        self.sock = socket.create_connection(
            (self.host, self.port),
            timeout=10.0
        )

        self.sock.settimeout(5.0)

        self.sock.sendall(MOOS_PROTOCOL)

        welcome = self.exchange([
            pack_message(
                "i", "",
                text=self.client_name,
                data_type="S"
            )
        ])

        if welcome and welcome[0]["type"] == "K":
            raise RuntimeError(welcome[0]["text"])

        if not welcome or welcome[0]["type"] != "W":
            raise RuntimeError("Invalid MOOS handshake")

        self.store(
            self.exchange(self.registration_messages())
        )

        self.running = True

        self.thread = threading.Thread(
            target=self.collect,
            daemon=True
        )

        self.thread.start()

    def collect(self):
        try:
            while self.running:
                started = time.monotonic()
                messages = self.exchange([
                    pack_message(
                        ".",
                        "",
                        source=self.client_name
                    )
                ])
                self.store(messages)
                delay = 0.1 - (
                    time.monotonic() - started
                )
                if delay > 0:
                    time.sleep(delay)
        except Exception as exc:

            if self.running:
                print(
                    f"MOOS communication error: {exc}"
                )

            self.running = False

    def snapshot(self):
        with self.lock:
            return self.values.copy()

    def close(self):

        self.running = False

        if self.sock is not None:

            try:
                self.sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass

            self.sock.close()
            self.sock = None

        if (
            self.thread is not None
            and self.thread is not threading.current_thread()
        ):
            self.thread.join(timeout=2.0)

        self.thread = None