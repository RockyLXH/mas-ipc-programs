/*
============================================================================
 Name : KnS-Position_to_Force_example.h
 Author  :	Elmo Motion Control - Application team
 Version : 1.0
 Description : 	GMAS C/C++ project header file for Template
============================================================================
*/

/*
============================================================================
 Project general functions prototypes
============================================================================
*/
void MainInit();
void MainClose();
int OnRunTimeError(const char *msg,  unsigned int uiConnHndl, unsigned short usAxisRef, short sErrorID, unsigned short usStatus) ;
void TerminateApplication(int iSigNum);
void Emergency_Received(unsigned short usAxisRef, short sEmcyCode) ;
int  CallbackFunc(unsigned char* recvBuffer, short recvBufferSize,void* lpsock);
int SILCallBackFunction(void);
int SILInit();
void WaitUntilConditionExStart(bool logic_in);
void WaitUntilConditionExEnd(bool logic_in);
void Change_Params();

//State machine prototypes
void Mov_to_Srch_Function();	// calls a sub-state function
void Mov_to_Touch_Down_function();	// calls a sub-state function
void Chng_OP_Torque_function();	// calls a sub-state function
void Mov_Torque_Profile_function();	// calls a sub-state function
void Chng_OP_Position_function();	// calls a sub-state function

/*
============================================================================
 States Machines constants
============================================================================
*/
#define 	FIRST_SUB_STATE			1
enum eMainStateMachines						// TODO: Change names of state machines to reflect dedicated project
{
	eInit		         = 	0,		//Main state - Initializing state
	eMov_to_Srch         = 	1,		//Main state - move to search
	eMov_to_Touch_Down   = 	2,		//Main state - move to touch down
	eChng_OP_Torque      = 	3,		//Main state - change OP mode to CST
	eMov_Torque_Profile  = 	4,		//Main state - move in torque profile
	eChng_OP_Position 	 = 	5,		//Main state - change OP mode to CSP
} ;

/*
============================================================================
 General constants
============================================================================
*/
#define 	MAX_AXES				2		// number of Physical axes in the system. TODO Update MAX_AXES accordingly
/*
============================================================================
 Application global variables
============================================================================
*/
int 	giTerminate;		// Flag to request program termination
int 	giXStatus ;
int 	giYStatus ;
// 	Thresholding parameters for implementing the program
int 	Position_Win_High = 1000000; //In counts
int 	Position_Win_Low = 900000;
int 	Velocity_Win_High = 45000;//65000;	//In counts per seconds
int 	Velocity_Win_Low = 0;//55000;
double 	Current_Win_High = 3;//In Amps
double 	Current_Win_Low = -3;
double 	Current_Win_Out = 0.3;// 1.2; //In mAmps
int Window_vel_length = 0;

//Motion and Application parameters
// Change the parameters according to your application
int Inital_Position = 50; // In UU (mm)
int Search_From_pos = 65; // UI 1 
//int Touchdown_Position = 4500;
int High_Spd = 50; // In UU (mm/s)
int Landing_Spd = 20;
int Touchdown_Pos = 75; // UI 2
int Const_Press_time = 20000; // 500000; UI 3
double Pressing_Current_Posi = 1800; //UF 1
double Pressing_Current_Vel_Posi = 25000;
double Pressing_Current_Acc_Posi = 25000;
double Pressing_Current_Neg = 50;
double Pressing_Current_Vel_Neg = 25000;
double Pressing_Current_Acc_Neg = 25000;
//For mode change over command compensation
bool flag_Changing_OP_Force_Pos = false;
bool flag_In_Target_Mode = true;//When 0x6060 == 0x6061
double Latched_Torque = 0;
int A1_OP_MODE = 0;

//
/*
============================================================================
 Global structures for Elmo's Function Blocks
============================================================================
*/
MMC_CONNECT_HNDL gConnHndl ;				// Connection Handle
CMMCConnection cConn ;
CMMCRTSingleAxis a1,a2 ;					// TODO : Update the names and number of the axes in the system
MMC_MOTIONPARAMS_SINGLE stSingleDefault ;	// Single axis default data
MMCPPGlobalRT g_cGloblaRT;
CMMCPIVarRT OP_mode, TORQUE_coreect_1;		//
