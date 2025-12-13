#include <iostream>
#include "UDPwithKUKA.h"

int main() {
    double Ts = 0.002;
    double Trec = 10.0;

    const int NoDataRec  = 50; // must be >= Java maxDoubles
    const int NoDataSend = 0;

    UDPwithKUKA udp(Trec, Ts, NoDataSend, NoDataRec);
    udp.UDP_Init(9999);

    double rx[NoDataRec]{};

    while (true) {
        int n = udp.UDP_Recieve(rx);
        if (n <= 0) continue;

        std::cout << "seq=" << udp.lastSequence()
                  << " count=" << n
                  << " first=" << rx[0] << "\n";

        if (n > 1 && rx[1] >= Trec) break; // if rx[1] is time
    }

    udp.UDP_Close("UDPDATA.m");
    return 0;
}
