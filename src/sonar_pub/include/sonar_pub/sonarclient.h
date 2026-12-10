
#ifndef SONARCLIENT_H
#define SONARCLIENT_H
#include<string>

struct sonarping{
    int16_t *pBrgs;
    uint8_t*pData;
    int nBeams;
    int nRows;
    double resolution;
};

struct sonarpara{
    int freqMode;//1:low frequency 2:high frequency
    double range;   //work range of sonar
    double gain;    //gain 0-100;
    double soundSpeed;
};

typedef void _callback (sonarping,void*);

class THSonarSDK{
public:
    explicit THSonarSDK();
    ~THSonarSDK();
    void setLocalInfo(std::string ipAddr,int port);
    void setServerInfo(std::string ipAddr,int port);
    bool start();
    void close();
    void fireSonar();
    void fireSonar(sonarpara para);
    //bool reconnectToSonar();

    void registerCallback(_callback callback,void*closure);


private:
    void *m_client;

};
#endif // SONARCLIENT_H
