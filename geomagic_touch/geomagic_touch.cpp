#include <windows.h> 
#include <iostream>
#include <HD/hd.h>
#include <HDU/hduError.h>
#include <HDU/hduVector.h>

#define pi 3.1415926535

HHD hHD;
HDSchedulerHandle servoLoopHandle;

int n = 3;
double taus[3] = { 0.0,0.0,0.0 };
double q[3] = { 0.0 };

bool schedulerStarted = false;
bool initialized = false;

typedef struct
{
	hduVector3Dd position;
} DeviceStateStruct;

DeviceStateStruct state;

void initialize();
HDCallbackCode HDCALLBACK ServoLoopCallback(void* pUserData);


int main()
{
	initialize();
}

void initialize() {
	HDErrorInfo error;
	hHD = hdInitDevice(HD_DEFAULT_DEVICE);
	if (HD_DEVICE_ERROR(error = hdGetError())) {
		std::cout << "Phantom Device not Found!";
		return;
	}

	servoLoopHandle = hdScheduleAsynchronous(ServoLoopCallback, &state, HD_DEFAULT_SCHEDULER_PRIORITY);

	if (!hdIsEnabled(HD_FORCE_OUTPUT))
		hdEnable(HD_FORCE_OUTPUT);

	if (!schedulerStarted)
	{
		hdStartScheduler();
		schedulerStarted = true;
		Sleep(500);
	}



	if (HD_DEVICE_ERROR(error = hdGetError()))
	{
		std::cout << "Servo loop initialization error";

		hdDisableDevice(hHD);
		exit(-1);
	}
	else
	{
		initialized = true;
		std::cout << "*** Phantom Robot initialized ***";
	}
}

HDCallbackCode HDCALLBACK ServoLoopCallback(void* pUserData)
{
	HHD hHD = hdGetCurrentDevice();
	hdBeginFrame(hHD);

	DeviceStateStruct* pos = static_cast<DeviceStateStruct*>(pUserData);
	//HD_CURRENT_POSITION - cartesiana
	hdGetDoublev(HD_CURRENT_JOINT_ANGLES, pos->position);

	HDdouble torque[3] = { 0.0, 0.0, 0.0 };

	for (int i = 0; i < n; i++)
	{
		if (abs(taus[i]) > 1)
		{
			torque[i] = 1500.0;
		}
		else
		{
			torque[i] = 1500.0 * taus[i];
		}
	}
	torque[0] *= -1.0;

	q[0] = -state.position[0];
	q[1] = (state.position[1] - 3.78 * pi / 180.0) * (90.0 / 88.42);
	q[2] = (state.position[2] - state.position[1] + 6.76 * pi / 180.0 - pi / 2.0) * (45.0 / 43.54); // For 3 dof

	hdSetDoublev(HD_CURRENT_JOINT_TORQUE, torque);

	hdEndFrame(hHD);

	return HD_CALLBACK_CONTINUE;
}