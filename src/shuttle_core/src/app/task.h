#ifndef _TASK_H_
#define _TASK_H_

#include "../middleware/motor.h"
#include "../driver/io/io_rec.h"
#include "../driver/can/can_drive.h"
#include "../driver/sensor/get_obstacle_dis.h"
#include "../driver/web/web_data.h"
#include "../app/web_control.h"
#include "../common/typestr.h"
#include "../driver/sensor/scan.h"
#include "rcs.h"
#include "../driver/network/tcp_client.h"
#include "motor_run.h"
#include "../driver/network/tcp_server.h"
//#include "../driver/camera/camera_udp.h"
#include "Parameter_Set.h"
#include "distance_calculator.h"
#include "rssi_collector.h"
#include "local_task_config.h"
#include "position_data_store.h"
#include "task_mode.h"
#include "../app/obstacle_avoidance.h"
#include "../common/fleet_state_reporter.h"


int Init_Model(void);

void Close_Model(void);

void Get_Model_Data(void);

void Task_Run(void);

void Get_To_Rcs_Data(HDCMDACK *ack_rcs_send);

void Set_Task_Stop(void);


#endif