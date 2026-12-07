/*
============================================================================
  Name : Position to Force functionality with Maestro and Platinum/Titanium drives
 Author :	Elmo Motion Control - Application team
 Version :	1.00
 Description : The following example supports the following functionalities:
- Movement to a setpoint where the part is at
- Changing velocity approching the setpoint and check if an impact has happend
- Change to Force mode and command torque profile
- Go back to position mode and move to the original position

-- The SIL callcabk function is used to read data deterministically and in the shortest amount of time
-- !! To make Change Operation Mode active, a Mapping of ECAT objects: 0x6060, 0x6061, 0x60B1, 0x60FF, 0x6040, 0x6041, 0x607A, 0x6064 and 0x6071(*) is mandatory !!

 The program works with CAN and EtherCAT.
============================================================================
*/
#include "mmc_definitions.h"
#include "mmcpplib.h"
#include "Position_to_Force_Control_Panel.h" // Application header file.
#include <iostream>
#include <sys/time.h> // For time structure
#include <signal.h>	  // For Timer mechanism
#include <chrono>
#include <thread>
#include <signal.h> // For Timer mechanism
#include <math.h>
#include <string>
#include <thread>
#include <mutex>

/*
============================================================================
 Function:				main()
 Input arguments:		None.
 Output arguments: 		None.
 Returned value:		None.
 Version:				Version 1.00
 Updated:				04/10/2015
 Modifications:			N/A

 Description:

 The main function of this sample project.
============================================================================
*/

/////////////////////Program Global variables///////////////////////////////

///////////////////////Timer variables/////////////////////////////////////
enum
{
	NS_PER_SECOND = 1000000000
};
struct timespec start, finish, delta;

///////////////////////Position to force logic variables///////////////////
int callback_tick = 0;
int position_win_tick = 0;
int velocity_win_tick = 0;
int current_win_tick = 0;
int current_out_win_tick = 0;
int position_val = 0;
int vel_val = 0;
double Curr_val = 0;
bool velocity_win = false, current_win = false, position_win = false, current_out_win = false; // Windows flag
bool Touch_down_1 = false;

///////////////////////State machine variables///////////////////
int State_signal_Main = 0;
// bool enable_state_machine = true;
int enable_state_machine = 1;

int main()
{
	try
	{
		//	Initialize system, axes and all needed initializations
		MainInit();
		g_cGloblaRT.Init(gConnHndl);
		SILInit(); // Initialize callback to count duration within window

		////////////////////////////////////////////////////////////////////////////////////////////
		/////////////////////////////////////// Init Axis for movement/////////////////////////////
		//
		// a1.SetPosition(0,0);// Change to homing
		// ** Home manually in testing ** Home immediate

		a1.PowerOn();
		//
		// Waiting for Motor on.
		// In the end of Motor On function the axis should be in StandStill state.
		giXStatus = a1.ReadStatus();
		while (!(giXStatus & NC_AXIS_STAND_STILL_MASK) && !(giXStatus & NC_AXIS_ERROR_STOP_MASK))
			giXStatus = a1.ReadStatus();
		//
		if (giXStatus & NC_AXIS_ERROR_STOP_MASK)
		{
			cout << "Axis a1 in Error Stop. Aborting.";
			exit(0);
		}
		//
		cout << "Axis a1 is powered on" << endl;
		//

		// enable_state_machine = a1.GetBoolParameter(MMC_I_COMM_EV_USR_1_AUX_PARAM, 1);

		// std::thread Module1(Change_params()); Can change params in a separate thread if needed...

		while (enable_state_machine)
		{
			////////////////////////////////////////////Main state machine//////////////////////////////
			switch (State_signal_Main)
			{
			case eInit:
			{
				sleep(1); // Sleep thread for 1sec to reset state-machine
				Change_Params();
				if (enable_state_machine)
				{
					cout << "Start Position to Force sequence" << endl;
					State_signal_Main = eMov_to_Srch;
				}

				// break;
			}
			case eMov_to_Srch:
			{
				Mov_to_Srch_Function(); // calls a sub-state machine function to handle the move to search process
				break;
			}
			case eMov_to_Touch_Down:
			{
				Mov_to_Touch_Down_function(); // calls a sub-state machine function to handle the searching process
				break;
			}
			case eChng_OP_Torque:
			{
				Chng_OP_Torque_function(); // calls a sub-state machine function to handle torque mode change
				break;
			}
			case eMov_Torque_Profile:
			{
				Mov_Torque_Profile_function(); // calls a sub-state machine function to torque profile
				break;
			}
			case eChng_OP_Position:
			{
				Chng_OP_Position_function(); // calls a sub-state machine function to Position mode change
				break;
			}
			// The default case. Should not happen, the user can implement error handling.
			default:
			{
				break;
			}
			}
		}
		/////////////////////////////////////////Shutting off axis//////////////////////////////////
		a1.PowerOff();

		while (!(giXStatus & NC_AXIS_DISABLED_MASK) && !(giXStatus & NC_AXIS_ERROR_STOP_MASK))
		{
			giXStatus = a1.ReadStatus();
		}

		if (giXStatus & NC_AXIS_ERROR_STOP_MASK)
		{
			cout << "Axis a1 in Error Stop. Aborting.";
			exit(0);
		}
		//
		cout << "Axis a1 is powered off" << endl;
		//
		/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
		//
		if (giXStatus & NC_AXIS_ERROR_STOP_MASK)
		{
			cout << "Axis a1 in Error Stop. Aborting.";
			exit(0);
		}
		/////////////////////////////////////////////////////////////////////////////////////////////////////////////

		// Close what needs to be closed before program termination
		MainClose();
		//
		// Terminate the application program back to the Operating System
		return 1;
	}
	catch (CMMCException &exception)
	{
		printf("Exception in function %s, axis ref=%s, err=%d, status=%d, bye\n", exception.what(), exception.axisName(), exception.error(), exception.status());
		MainClose();
		exit(0);
	}
	catch (...)
	{
		std::cerr << "Unknown exception caught\n";
		MainClose();
		exit(0);
	}
}

////////////////////////////////////State machine functions - Start/////////////////////////////////
/*
============================================================================
 Function:				Mov_to_Srch_Function()
 Input arguments:		None.
 Output arguments: 		None.
 Returned value:		None.
 Modifications:			N/A
 Description: Moving to search, to limit speed / current
============================================================================
*/
void Mov_to_Srch_Function()
{
	cout << "Move to Search" << endl;
	////////////////////////////////////////// Axis 1 - Move to Search /////////////////////////
	a1.MoveAbsolute(Touchdown_Pos, High_Spd, MC_ABORTING_MODE); // Move to Touchdown at Touchdown_Pos

	giXStatus = a1.ReadStatus();
	// Waiting for Move Absolute to cross the Search threshold
	while (a1.GetActualPosition() < Search_From_pos) // Wait until axis crossed the search threshold, searching from 3000
	{
	}
	State_signal_Main = eMov_to_Touch_Down;
}

/*
============================================================================
 Function:				Mov_to_Touch_Down_function()
 Input arguments:		None.
 Output arguments: 		None.
 Returned value:		None.
 Modifications:			N/A
 Description: Moving to known hard stop, checking for impact cycically
============================================================================
*/
void Mov_to_Touch_Down_function()
{
	cout << "Move to Touchdown" << endl;
	//////////////////////////// Axis 1 - Move to touch-down //////////////////////////////////////////////////
	a1.MoveAbsolute(Touchdown_Pos, Landing_Spd, MC_ABORTING_MODE); // Abort previous motion, move in different speed for searching

	////////////////////// Windowing by Current ////////////////////////////////
	// ////////////////// The SIL callback function preempts the thread, samples the current, and check if in bounds  ///////////////
	// while((velocity_win_tick < 10)&&(current_out_win_tick < 10)) // The User may also choose to threshold velocity
	while (current_out_win_tick < 10) // Check current only, Program waits for condition to transition to Force mode
	{
		// Wait until within/outside window for a defined duration - Hands thread, please be mindful
		// Touch-down is triggered at on current rising above threshold with reduced velocity for 10 cycles (2.5ms at 250us ECAT cycle)
	}
	Touch_down_1 = true; // Rise flag for touch-down start
	////////////////////////// Touch-down!!! ////////////////////////////////////
	State_signal_Main = eChng_OP_Torque; // Load state for the state machine
}

/*
============================================================================
 Function:				Chng_OP_Torque_function()
 Input arguments:		None.
 Output arguments: 		None.
 Returned value:		None.
 Modifications:			N/A
 Description: Change operation mode to Force control
============================================================================
*/
void Chng_OP_Torque_function()
{
	cout << "Change OP mode to Torque control" << endl;
	giXStatus = a1.ReadStatus();

	///////////////////// Position to Force mode ///////////////////////////
	WaitUntilConditionExStart(Touch_down_1); // Clear FB's

	a1.SetOpMode(OPM402_CYCLIC_SYNC_TORQUE_MODE, eMMC_EXECUTION_MODE_QUEUED, Curr_val * 1000, 1); // Set Torque mode with inital torque command (500mAmps in this case)

	// X -> a1.SetOpMode(OPM402_CYCLIC_SYNC_TORQUE_MODE, eMMC_EXECUTION_MODE_IMMEDIATE, 50, 1); //Execution mode immediate throws an error when issued on movement...
	while (!(a1.GetOpMode() == 10) && !(giXStatus & NC_AXIS_ERROR_STOP_MASK))
	{
		// Continuously check for Operation Mode change
		giXStatus = a1.ReadStatus();
	}

	State_signal_Main = eMov_Torque_Profile; // Operation Mode changed, load next state
}

void Change_Params()
{
	Search_From_pos = a1.GetBoolParameter(MMC_I_COMM_EV_USR_1_PARAM, 0);
	Touchdown_Pos = a1.GetBoolParameter(MMC_I_COMM_EV_USR_2_PARAM, 0);
	Const_Press_time = a1.GetBoolParameter(MMC_I_COMM_EV_USR_3_PARAM, 0);
	Pressing_Current_Posi = a1.GetParameter(MMC_F_COMM_EV_USR_1_PARAM, 0);
	// a1.SetBoolParameter(0, MMC_I_COMM_EV_USR_4_PARAM, 0);

	cout << "Search from Postion: " << Search_From_pos << "Search from Postion: " << Touchdown_Pos << "Search from Postion: " << Const_Press_time << endl;
}

/*
============================================================================
 Function:				Mov_Torque_Profile_function()
 Input arguments:		None.
 Output arguments: 		None.
 Returned value:		None.
 Modifications:			N/A
 Description: Move in Torque profile, FB are inseted to a queue
============================================================================
*/
void Mov_Torque_Profile_function()
{
	cout << "Move in Torque profile" << endl;
	//////////////////Begin torque profile positive//////////////////////
	// a1.MoveTorque(1800, 25000, 50000, MC_BUFFERED_MODE); // Press in 1800 mAmps (notice rated torque)
	a1.MoveTorque(Pressing_Current_Posi, Pressing_Current_Vel_Posi, Pressing_Current_Acc_Posi, MC_BUFFERED_MODE); // Press in 1800 mAmps (notice rated torque)

	a1.Dwell(1e6); // Time is in useconds
	// usleep(2000000);
	/////////////////Begin torque profile negative///////////////////////
	a1.MoveTorque(50, 25000, 50000, MC_BUFFERED_MODE); // Command is in buffered mode

	// a1.Dwell(1e6); // Time is in milliseconds
	sleep(1); // Sleep for 1 second to allow torque profile to complete, the user may also choose to wait for a status flag
	giXStatus = a1.ReadStatus();
	// Wait until Torque Profile is completed
	// while ( !(giXStatus & NC_AXIS_ERROR_STOP_MASK ) && !((giXStatus & 0x40000000) && (giXStatus & 0x00000080)))
	// {
	// 	// Continuously check for status
	// 	giXStatus = a1.ReadStatus();
	// }

	Touch_down_1 = false; // Reset touchdown flag

	State_signal_Main = eChng_OP_Position; // Load Next state
										   ///////////////////////////////////////////Return to Position mode//////////////////////////
}

/*
============================================================================
 Function:				Chng_OP_Position_function()
 Input arguments:		None.
 Output arguments: 		None.
 Returned value:		None.
 Modifications:			N/A
 Description: Change opeartion mode back to Position
============================================================================
*/
void Chng_OP_Position_function()
{
	cout << "Change OP mode to Position control" << endl;
	Latched_Torque = a1.GetActualCurrent(); // Latch actual current to offset Torque at change over OP MODE
	// usleep(100*Const_Press_time);
	a1.SetOpMode(OPM402_CYCLIC_SYNC_POSITION_MODE, eMMC_EXECUTION_MODE_QUEUED, a1.GetActualPosition(), 1); // Change OP mode, enter FB queue

	// flag_Changing_OP_Force_Pos = true;//Change OP mode start
	//  g_cGloblaRT.SetSILDoubleData(6 ,1);//Set catch change MODE operation in the recorder
	while (!(a1.GetOpMode() == 8) && !(giXStatus & NC_AXIS_ERROR_STOP_MASK)) // Thread waits until OP mode has changed
	{
		giXStatus = a1.ReadStatus();
	}

	// g_cGloblaRT.SetSILDoubleData(6 ,0);//Set catch change MODE operation, in recorder

	a1.MoveAbsolute(Inital_Position, 10000, MC_ABORTING_MODE); // Move to back to start - For this voice-coil 500 cnts

	giXStatus = a1.ReadStatus();

	while (!(giXStatus & NC_AXIS_STAND_STILL_MASK) && !(giXStatus & NC_AXIS_ERROR_STOP_MASK)) // Wait for the axis to return to the original position
	{
		giXStatus = a1.ReadStatus();
	}

	sleep(1);

	State_signal_Main = eInit; // Load first state, resets state machine
							   // enable_state_machine = false; // Uncomment for single shot
}
////////////////////////////////////State machine functions - End/////////////////////////////////

/*
============================================================================
 Function:				MainInit()
 Input arguments:		None.
 Output arguments: 		None.
 Returned value:		None.
 Version:				Version 1.00
 Updated:				10/03/2011
 Modifications:			N/A

 Description:

 Initilaize the system, including axes, communication, etc.
============================================================================
*/
void MainInit()
{
	// Here will come initialization code for all system, axes, communication etc.
	//
	struct sigaction stSigAction;
	//
	// Init the sigAction structure.
	memset(&stSigAction, 0, sizeof(stSigAction));
	stSigAction.sa_handler = &TerminateApplication;
	// Initialized case of CTRL+C.
	sigaction(SIGINT, &stSigAction, NULL);
	//
	// InitializeCommunication to the GMAS:
	//
	gConnHndl = cConn.ConnectIPCEx(0x7fffffff, (MMC_MB_CLBK)CallbackFunc);
	//
	// 	Enable throw feature.
	CMMCPPGlobal::Instance()->SetThrowFlag(true, false);
	//
	// Register Run Time Error Callback function
	CMMCPPGlobal::Instance()->RegisterRTE(OnRunTimeError);
	//
	// Register the callback function for Emergency:
	cConn.RegisterEventCallback(MMCPP_EMCY, (void *)Emergency_Received);
	//
	// Initialize default parameters. This is not a must. Each parameter may be initialized individually.
	/*
	stSingleDefault.fEndVelocity	= 0 ;
	stSingleDefault.dbDistance 		= 100000 ;
	stSingleDefault.dbPosition 		= 0 ;
	stSingleDefault.fVelocity 		= 100000 ;
	stSingleDefault.fAcceleration 	= 1000000 ;
	stSingleDefault.fDeceleration 	= 1000000 ;
	stSingleDefault.fJerk 			= 20000000 ;
	stSingleDefault.eDirection 		= MC_POSITIVE_DIRECTION ;
	stSingleDefault.eBufferMode 	= MC_BUFFERED_MODE ;
	stSingleDefault.ucExecute 		= 1 ;
	*/
	stSingleDefault.fEndVelocity = 0;
	stSingleDefault.dbDistance = 1000;
	stSingleDefault.dbPosition = 0;
	stSingleDefault.fVelocity = 30;
	stSingleDefault.fAcceleration = 50;
	stSingleDefault.fDeceleration = 50;
	stSingleDefault.fJerk = 30;
	stSingleDefault.eDirection = MC_POSITIVE_DIRECTION;
	stSingleDefault.eBufferMode = MC_BUFFERED_MODE;
	stSingleDefault.ucExecute = 1;
	//
	// TODO: Update number of necessary axes:
	//
	a1.InitAxisData("Picker.Axis 1", gConnHndl);
	a2.InitAxisData("Picker.Axis 2", gConnHndl);
	//
	// Set default motion parameters. TODO: Update for all axes.
	a1.SetDefaultParams(stSingleDefault);
	a2.SetDefaultParams(stSingleDefault);
	//
	// You may of course change internal parameters manually:
	a1.m_fAcceleration = 10000;

	//
	giXStatus = a1.ReadStatus();
	if (giXStatus & NC_AXIS_ERROR_STOP_MASK)
	{
		a1.ResetAsync();
		giXStatus = a1.ReadStatus();
		if (giXStatus & NC_AXIS_ERROR_STOP_MASK)
		{
			cout << "Axis a1 in Error Stop. Aborting.";
			exit(0);
		}
	}
	//
	giYStatus = a2.ReadStatus();
	if (giYStatus & NC_AXIS_ERROR_STOP_MASK)
	{
		a2.Reset();
		giYStatus = a2.ReadStatus();
		if (giYStatus & NC_AXIS_ERROR_STOP_MASK)
		{
			cout << "Axis a2 in Error Stop. Aborting.";
			exit(0);
		}
	}
	giXStatus = a1.ReadStatus();
	giXStatus = a1.GetPLCOpenStatus();
	//
	return;
}
/*
============================================================================
 Function:				MainClose()
 Input arguments:		None.
 Output arguments: 		None.
 Returned value:		None.
 Version:				Version 1.00
 Updated:				10/03/2011
 Modifications:			N/A

 Description:

 Close all that needs to be closed before the application program is
 terminated.
============================================================================
*/
void MainClose()
{

	//	Here will come code for all closing processes

	MMC_CloseConnection(gConnHndl);
	return;
}

void WaitUntilConditionExStart(bool logic_in) // Wait until CSP, used to clear FB queue and change OP mode
{
	MMC_WAITUNTILCONDITIONFBEX_IN waitUntilExIn;
	memset(&waitUntilExIn, 0, sizeof(waitUntilExIn));
	waitUntilExIn.dbReferenceValue = 8;
	waitUntilExIn.eOperationType = MC_CONDITIONFB_OP_EQUAL;
	waitUntilExIn.iParameterID = 2; // MMC_OP_MODE_PARAM
	// MMC_AXIS_OP_MOTION_MODE_PARAM
	waitUntilExIn.iParameterIndex = 0;
	waitUntilExIn.ucExecute = 1;
	waitUntilExIn.ucDirection = 3;
	waitUntilExIn.ucAbort = 1;
	waitUntilExIn.usSourceAxisReference = a1.GetRef();
	a1.WaitUntilConditionFBEX(waitUntilExIn);
}

void WaitUntilConditionExEnd(bool logic_in) // Wait until CST, used to clear FB queue and change OP mode
{
	MMC_WAITUNTILCONDITIONFBEX_IN waitUntilExIn;
	memset(&waitUntilExIn, 0, sizeof(waitUntilExIn));
	waitUntilExIn.dbReferenceValue = 10;
	// waitUntilExIn.dbReferenceValue = 1;
	waitUntilExIn.eOperationType = MC_CONDITIONFB_OP_EQUAL;
	waitUntilExIn.iParameterID = 2; // MMC_OP_MODE_PARAM
	// waitUntilExIn.iParameterID = 33;//MMC_COMM_I_EV_USR_1_PARA
	waitUntilExIn.iParameterIndex = 0;
	waitUntilExIn.ucExecute = 1;
	waitUntilExIn.ucDirection = 3;
	waitUntilExIn.ucAbort = 1;
	waitUntilExIn.usSourceAxisReference = a1.GetRef();
	a1.WaitUntilConditionFBEX(waitUntilExIn);
}

/* ~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
 Function:	SILInit()
 Description:
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~ */
int SILInit()
{
	// Making sure the sync timer is not active
	MMC_DestroySYNCTimer(gConnHndl);

	MMC_SetRTUserCallback(gConnHndl, 1);

	// create sync timer that will execute SILCallBackFunction() Every EtherCAT cycles, if you wish to run it every 2 EtherCAT than change to 2
	MMC_CreateSYNCTimer(gConnHndl, SILCallBackFunction, 1);

	return 0;
}

void sub_timespec(struct timespec t1, struct timespec t2, struct timespec *td) // Checking time differential
{
	td->tv_nsec = t2.tv_nsec - t1.tv_nsec;
	td->tv_sec = t2.tv_sec - t1.tv_sec;
	if (td->tv_sec > 0 && td->tv_nsec < 0)
	{
		td->tv_nsec += NS_PER_SECOND;
		td->tv_sec--;
	}
	else if (td->tv_sec < 0 && td->tv_nsec > 0)
	{
		td->tv_nsec -= NS_PER_SECOND;
		td->tv_sec++;
	}
}

/* ~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
	Function 	:	SILCallBackFunction
	Description	:	Callback function at EtherCAT cycle TODO
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~ */
int SILCallBackFunction(void)
{
	// g_cGloblaRT.SetSILDoubleData(7 ,g_cGloblaRT.GetCycleCounter());//Set recorder to watch the SIL cycles
	callback_tick++;

	/////////////////Processing input - state machine logic - Start/////////////////////////////////
	// Windowing position
	position_val = a1.GetActualPositionINT();
	if ((position_val > Position_Win_Low) && (position_val < Position_Win_High)) // In counts
	{
		position_win = true;
	}
	else
	{
		position_win = false;
	}

	// Windowing velocity
	vel_val = a1.GetActualVelocityINT();

	if ((vel_val > Velocity_Win_Low) && (vel_val < Velocity_Win_High)) // In counts per second
	{
		velocity_win = true;
		// cout << "Inside velocity window" << endl;
	}
	else
	{
		velocity_win = false;
	}

	// Windowing current
	Curr_val = a1.GetActualCurrent(); // Not using filters
	// Curr_val_1 = a2.GetActualCurrent();
	// Curr_val = FIR_1_output;   			//Using filters

	if ((Curr_val > Current_Win_Low) && (Curr_val < Current_Win_High)) // In milli-amps
	{
		current_win = true;
	}
	else
	{
		current_win = false;
	}

	// Windowing current - Threshold
	if (Curr_val > Current_Win_Out) // In milli-amps
	{
		current_out_win = true;
	}
	else
	{
		current_out_win = false;
	}
	// Count the number of cycles when in the Window, saturate at 10 cycles
	if ((position_win) && (position_win_tick < 10)) // In counts, saturate count of ticks...
	{
		position_win_tick++;
	}
	else if (!position_win)
	{
		// Outside window, reset ticks
		position_win_tick = 0;
	}
	else
	{
		position_win_tick = 0;
	}

	if ((velocity_win) && (velocity_win_tick < 10)) // In counts
	{
		velocity_win_tick++;
	}
	else if (!velocity_win)
	{
		velocity_win_tick = 0;
	}

	if ((current_win) && (current_win_tick < 10)) // In counts
	{
		current_win_tick++;
	}
	else if (!current_win)
	{
		current_win_tick = 0;
	}

	if ((current_out_win) && (current_out_win_tick < 10)) // In counts
	{
		current_out_win_tick++;
	}
	else if (!current_out_win)
	{
		current_out_win_tick = 0;
	}

	/////////////////Processing input - state machine logic - End///////////////////////////////////

	if (callback_tick > 20) // Roll-over application cycle of 4ms at 250us ECAT cycle
	{
		callback_tick = 0;
	}

	return 0;
}

//////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
//	Function name	:	void callback function																		//
//	Created			:	Version 1.00																				//
//	Updated			:	3/12/2010																					//
//	Modifications	:	N/A																							//
//	Purpose			:	interupt function 																			//
//																													//
//	Input			:	N/A																							//
//	Output			:	N/A																							//
//	Return Value	:	int																							//
//	Modifications:	:	N/A																							//
//////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
int CallbackFunc(unsigned char *recvBuffer, short recvBufferSize, void *lpsock)
{
	// Which function ID was received ...
	switch (recvBuffer[1])
	{
	case EMCY_EVT:
		//
		// Please note - The emergency event was registered.
		// printf("Emergency Event received\r\n") ;
		break;
	case MOTIONENDED_EVT:
		printf("Motion Ended Event received\r\n");
		break;
	case HBEAT_EVT:
		printf("H Beat Fail Event received\r\n");
		break;
	case PDORCV_EVT:
		printf("PDO Received Event received - Updating Inputs\r\n");
		break;
	case DRVERROR_EVT:
		printf("Drive Error Received Event received\r\n");
		break;
	case HOME_ENDED_EVT:
		printf("Home Ended Event received\r\n");
		break;
	case SYSTEMERROR_EVT:
		printf("System Error Event received\r\n");
		break;
		/* This is commented as a specific event was written for this function. Once it occurs
		 * the ModbusWrite_Received will be called
			case MODBUS_WRITE_EVT:
			// TODO Update additional data to be read such as function parameters.
			// TODO Remove return 0 if you want to handle as part of callback.
			return 0;
			printf("Modbus Write Event received - Updating Outputs\r\n") ;

			break ;
		*/
		//
	}
	return 1;
}

///////////////////////////////////////////////////////////////////////
//	Function name	:	int OnRunTimeError(const char *msg,  unsigned int uiConnHndl, unsigned short usAxisRef, short sErrorID, unsigned short usStatus)
//	Created			:	Version 1.00
//	Updated			:	20/05/2010
//	Modifications	:	N/A
//	Purpose			:	Callback function in case a Run Time Error was received.
//	Input			:	const char - *msg, unsigned int - uiConnHndl, unsigned short - usAxisRef, short - sErrorID, unsigned short - usStatus.
//	Output			:	N/A
//	Return Value	:	void
//
//	Modifications:	:	N/A
//////////////////////////////////////////////////////////////////////
int OnRunTimeError(const char *msg, unsigned int uiConnHndl, unsigned short usAxisRef, short sErrorID, unsigned short usStatus)
{
	MMC_CloseConnection(uiConnHndl);
	printf("MMCPPExitClbk: Run time Error in function %s, axis ref=%d, err=%d, status=%d, bye\n", msg, usAxisRef, sErrorID, usStatus);
	exit(0);
}

///////////////////////////////////////////////////////////////////////
//	Function name	:	void terminate_application(int iSigNum)
//	Created			:	Version 1.00
//	Updated			:	20/05/2010
//	Modifications	:	N/A
//	Purpose			:	Called in case application is terminated, stop modbus, engines, and power off engines
//	Input			:	int iSigNum - Signal Num.
//	Output			:	N/A
//	Return Value	:	void
//
//	Modifications:	:	N/A
//////////////////////////////////////////////////////////////////////
void TerminateApplication(int iSigNum)
{
	//
	printf("In Terminate Application ...\n");
	giTerminate = 1;
	sigignore(SIGALRM);
	//
	switch (iSigNum)
	{
	// Handle ctrl+c.
	case SIGINT:
		// TODO Close what needs to be closed before program termination.
		exit(0);
		break;
	default:
		break;
	}
	return;
}

///////////////////////////////////////////////////////////////////////
//	Function name	:	void Emergency_Received(unsigned short usAxisRef, short sEmcyCode)
//	Created			:	Version 1.00
//	Updated			:	20/05/2010
//	Modifications	:	N/A
//	Purpose			:	Callback function in case an Emergency event was received.
//	Input			:	unsigned short - usAxisRef, short - sEmcyCode.
//	Output			:	N/A
//	Return Value	:	void
//
//	Modifications:	:	N/A
//////////////////////////////////////////////////////////////////////
void Emergency_Received(unsigned short usAxisRef, short sEmcyCode)
{
	printf("Emergency Message Received on Axis %d. Code: %x\n", usAxisRef, sEmcyCode);
}
