#include <iostream>
#include <Eigen/Dense>
#include <iostream>
#include <ws2tcpip.h>
#include <string>
#include <sstream>
#include <Eigen/Dense>
#include <fstream>

#define IP_ADD  "127.0.0.1"


using namespace std;
using namespace Eigen;

/* ---------- Function Declaration ----------- */
class UDPwithKUKA
{
public:
	UDPwithKUKA(double t_rec, double  samplingTime, const int   SendNoData, const int   RecNoData);
	~UDPwithKUKA();

	void UDP_Init(void);
	void UDP_Close(void);
	string serialize(double datatoserialize[], const int NoData);
	void deserialize(string str, double deserializeData[]);
	void UDP_Send(double Data[]);
	void UDP_Recieve(double RecievedData[]);
	void UDP_Rec(double Data[], const int NoDataToRec);
	void saveData();




private:

	/* ---------- Global Variables ---------- */
	sockaddr_in _server;
	SOCKET _out;
	SOCKET _in;
	sockaddr_in _client;
	int _ClientLength = sizeof(_client);

	int _itr;
	double _t_rec;  // record time
	double _samplingTime;
	int   _NoDataSend;
	int   _NoDataRec;
	double _iiwaTime;



	Matrix <double, Dynamic, Dynamic> _datReci;
	Matrix <double, Dynamic, Dynamic> _datSend;

};




