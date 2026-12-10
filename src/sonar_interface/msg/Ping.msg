std_msgs/Header header

float64 range               # Maximum range value in this ping
float64 gain_percent         # Percentage of gain (not documented)

float64 sound_speed    # Speed of sound used by the sonar for range calculations (m/s)
float64 range_resolution     # Distance between 2 rows in the ping image data.

uint8   frequency_mode          # 1 is "low frequency" (1.2MHz), 2 is high frequency (2.1 MHz)


uint16  n_ranges             # Height of the ping image data.
uint16  n_beams              # Width  of the ping image data.

int16[] bearings            # Bearing angle of each column of the sonar data
                            # (in 100th of a degree, multiply by 0.01 to get a
                            # value in degrees).
                            # The sonar image is not sampled uniformly in the
                            # bearing direction.

uint8[] ping_data            # Ping data (is a row major image in little-endian).
                            # Size in bytes of each pixel is given in the
                            # sampleSize field. The size in bytes of each line
                            # is given in the step field.  If the hasGains
                            # field is true, each row starts with 4 bytes
                            # containing gain of the row (encoded as a little
                            # endian uint32. Divide the whole row by the square
                            # root of this gain to have consistent value across
                            # the image data).
