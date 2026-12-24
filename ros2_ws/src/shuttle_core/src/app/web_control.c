#include "web_control.h"
#include "../driver/web/web_data.h"
#include "../app/web_control.h"
#include "../driver/can/can_motor.h"
#include "../middleware/motor.h"
#include "task.h"
#include "../common/typestr.h"
#include "motor_run.h"
#include "math.h"
#include "stdlib.h"
#include "string.h"
#include "local_execution.h"
#include "../common/log.h"


// 本地状态跟踪，用于检测g_web_data值的变化
static unsigned char last_Sforward = 2;
static unsigned char last_Sback = 2;
static unsigned char last_Cleft = 2;
static unsigned char last_Cright = 2;
static unsigned char last_straight = 2;
static unsigned char last_cross = 2;
static unsigned char last_up = 2;
static unsigned char last_location = 2;
static unsigned char last_mode = 2;
static unsigned char last_reset = 2;
static unsigned char last_run_all_map = 2;

// web定位状态
// static unsigned char RamData.web_location = 0;
// static unsigned char RamData.web_mode = 0;
static unsigned char HtoAflag = 0;
static unsigned char init_OK = 0;
static unsigned char activate_flag = 0;
static unsigned char click_reset_flag = 0;
static unsigned char alarmflag = 0;

// 点动计数器（网络超时保护）
static int press_count = 0;
#define PRESS_TIMEOUT 150  // 150 * 50ms = 7500ms 网络超时（对齐 shuttle-本地任务-vis）

unsigned char app_show_data[SHOW_DATA_SIZE] = {0};


unsigned int sensor_time_cnt = 0; //孔光电闪烁计数



void clear_errflag(void) //清错误字及各标志位
{
	char i = 0;
	unsigned char jack_dir = 0;
	pthread_mutex_lock(&RamData_mutex);           
    ClrRam(RamData.Err_state,sizeof(RamData.Err_state));
    ClrRam(RamData.sysState, sizeof(RamData.sysState) + sizeof(RamData.sysState_st));    	
    RamData.z_run_s_commd = 0;
    RamData.h_run_s_commd = 0;
	RamData.Zrun_s_commd_record = 0;
	RamData.Hrun_s_commd_record = 0; 
	RamData.run_begin = 0;
    RamData.can_sent_tm = 0; 
    RamData.encode_adjust_flag = 0;
    RamData.encode_adjust_flagH = 0;
    RamData.zhuanwanban = 0;
    // 复位清错不强行清零 hasrack，避免载货异常复位后丢失真实载货状态（PES 下发新任务会覆盖 hasrack）。
    RamData.jack_pick_put = 0;
    RamData.taskResult = 0;
    RamData.pes_taskResult = 0;
    RamData.task_source = 0;
    RamData.trajectory_active = 0;
    LocalExecution_Invalidate();
	g_scan_data.scan_flag = 0;
	jack_dir = RamData.jack_dir;
	pthread_mutex_unlock(&RamData_mutex);

	motor_clear_count(ZrunID);
	if(jack_dir == 0 || jack_dir == 5)  motor_clear_count(JackID);
	
	for(i=0; i<10; i++) //清码值
	{
		app_show_data[90+i] = 0;
	}
    click_reset_flag = 0;
    alarmflag = 0;
	
	Clear_Scan_Data();
}

// 处理定位动作
static void process_location_action(void)
{
    // 只在值变化时才处理
    if (g_web_data.location != last_location) {
        last_location = g_web_data.location;
        switch (g_web_data.location) {
            case 0:  // 关定位
                RamData.web_location = 0;
                app_show_data[32] = 0;
                break;
            case 1:  // 开定位
                RamData.web_location = 1;
                app_show_data[32] = 1;
                break;
            default:
                break;
        }
    }
}

/**
 * @brief 手自动切换
 */
static void process_mode_action(void)
{
    // 只在值变化时才处理
    if (g_web_data.mode != last_mode) {
        
        switch(g_web_data.mode) //模式切换 1自动 0手动
        {
            case 0:        //手动  清扫描数值
                pthread_mutex_lock(&RamData_mutex);
                RamData.web_mode = 0;
                RamData.run_mode = 0;
                pthread_mutex_unlock(&RamData_mutex);
                app_show_data[30] = 0;
                last_mode = g_web_data.mode;
                // g_web_data.mode = 2;
                break;
            case 1:      //切到自动
            {
                scan_data_t mode_scan_snapshot;
                memset(&mode_scan_snapshot, 0, sizeof(mode_scan_snapshot));
                Get_Scan_Data(&mode_scan_snapshot);
                pthread_mutex_lock(&RamData_mutex);
                RamData.web_mode = 1;//自动
                pthread_mutex_unlock(&RamData_mutex);
                app_show_data[30] = 1;
                if(((app_show_data[44] == 0) && (RamData.web_location == 1) && (g_IO.StraightPostion1 == postion_touch_on) && (g_IO.StraightPostion2 == postion_touch_on) &&
                    ((RamData.jack_dir == 2) ||
                     (RamData.hasrack == 1 && RamData.jack_dir == 3 &&
                      (g_IO.Front_thing == 1 || g_IO.Back_thing == 1))))
                || ((app_show_data[44] == 0) && (RamData.web_location == 1) && (g_IO.CrossLeft == postion_touch_on) && (g_IO.CrossRight == postion_touch_on) && (RamData.jack_dir == 1) &&
                    (RamData.hasrack == 0 || g_IO.Front_thing == 1 || g_IO.Back_thing == 1))) //无告警，开启定位,直行前后光电,扫码都检测到
                {
                    motor_clear_count(ZrunID);

                    if(mode_scan_snapshot.scan_flag != 1 || mode_scan_snapshot.commu_timeout != 0) //未收到有效扫码或通讯超时
                    {
                        if(FlashInfo.factorytest_mode != 1)
                        {
                            Err_scan = 1;
                            last_mode = g_web_data.mode;                           
                        }
                    }

                    if(HtoAflag == 0) //顶升初始化
                    {
                        RamData.led_state = 4; //绿闪
                        if(RamData.jack_dir == 1 || RamData.jack_dir == 2 ||
                           (RamData.hasrack == 1 && RamData.jack_dir == 3))
                        {
                            HtoAflag=1;
                        } else
                        {
    //                    if(StraightPostion1 == postion_touch_on && StraightPostion2 == postion_touch_on)
    //                    {
    //                        motor_jacking_init();
    //                    }
                        }
                    }
                }
                else
                {
                    if(RamData.web_location == 0) //未开启定位
                    {
                        Err_location = 1;
                    }
                    if((app_show_data[18] == 0) && ((app_show_data[19]) == 0))
                    {
                        Err_Dingwei = 1;
                        Err_HDingwei = 1;
                        Err_jack_init = 1; //顶升未初始化

                    }else if((app_show_data[18] == 1) && ((app_show_data[19]) == 0))
                    {
                        if((g_IO.StraightPostion1 == postion_touch_off) || (g_IO.StraightPostion2 == postion_touch_off))
                        {
                            Err_Dingwei = 1;
                        }
                    }
                    else if((app_show_data[18] == 0) && ((app_show_data[19]) == 1))
                    {
                        if((g_IO.CrossLeft == postion_touch_off) || (g_IO.CrossRight == postion_touch_off))
                        {
                            Err_HDingwei = 1;
                        }
                    }
                }

                // 告警
                if(RamData.err_total == 1) //有告警 红灯亮
                {
                    alarmflag = 1; //系统进入过告警
                    //g_web_data.web_reset = 2; //	未复位					
                    HtoAflag = 0;
                    app_show_data[44] = 1; //报警图标  三角红
                    if(RamData.CapLow) //电压低
                    {
                        RamData.led_state = 5;   //蓝
                    }
                    else
                    {
                        RamData.led_state = 1;   //红
                    }
                    motor_stop(2,JackID);
                    last_mode = g_web_data.mode;
                    // g_web_data.mode = 2;
                }
                else if(RamData.err_total == 0) //无告警
                {
                    if(HtoAflag == 1)  //顶升初始化完成
                    {
						pthread_mutex_lock(&RamData_mutex);
                        RamData.run_mode = 1; //送给WCS 设备运行模式 0：手动；1：自动；
                        pthread_mutex_unlock(&RamData_mutex);
						init_OK = 1;
                        Flash_ready = 1;
                        if(RamData.CapLow) //电压低
                        {
                            RamData.led_state = 5;   //蓝
                        }
                        else
                        {
                            RamData.led_state = 2;   //绿
                        }
                        RamData.web_mode = 1;
                        last_mode = g_web_data.mode;
                    }
                }
                break;
            }



            case 2: //自动
                HtoAflag = 0;
                break;

            default:
                break;

        }
    }
}



/**
 * @brief 处理直行前动作
 * 参考 g_web_data.c 中的 move_Sforward_action
 */
static void process_Sforward_action(void)
{
    // 只在值变化时才处理
    if (g_web_data.Sforward != last_Sforward) {
        last_Sforward = g_web_data.Sforward;

        switch (g_web_data.Sforward) {
            case 0:  // 松开
                press_count = 0;
                RamData.run_begin = 0;  // order_stop
                app_show_data[12] = 0;
                Motor_RunZ_stop();
                break;

            case 1:  // 按下
                Clear_Scan_Data();
                if(RamData.jack_dir == 1) break; //非横行状态时可动
                press_count = 0;
                if (RamData.web_location == 1) {  // 定位功能开启
                    app_show_data[12] = 1;
                    if ((g_IO.StraightPostion1 == postion_touch_on) && (g_IO.StraightPostion2 == postion_touch_on)) {
                        // 前后都到位，停止
                        RamData.run_begin = 0;  // order_stop
                        Motor_RunZ_stop();
                    } else if ((g_IO.StraightPostion1 == postion_touch_off) && (g_IO.StraightPostion2 == postion_touch_off)) {
                        if ((g_IO.Hole_math_X == 0) && (g_IO.Hole_math_Y == 0)) {
                            RamData.run_begin = 0;  // order_stop
                            Motor_RunZ_stop();
                        } else {
                            // 运行直行
                            RamData.run_begin = order_no1;  // order_no1
                            Motor_RunZ_Low(2);  // 前
                        }
                    } else {
                        // 运行直行
                        RamData.run_begin = order_no1;  // order_no1
                        Motor_RunZ_Low(2);  // 前
                    }
                } else if (RamData.web_location == 0) {  // 定位功能关闭
                    RamData.web_ctr_run_tm = 0;
                    app_show_data[12] = 1;
                    RamData.run_begin = order_no1;  // order_no1
                    Motor_RunZ_Low(4);  // 前低速
                }
                break;
            default:
                break;
        }
    } else {
        // 值未变化，处理持续按下的逻辑
        if (g_web_data.Sforward == 1) {
            if (RamData.web_location == 1) {  // 定位功能开启
                app_show_data[12] = 1;
                if ((g_IO.StraightPostion1 == postion_touch_on) && (g_IO.StraightPostion2 == postion_touch_on)) {
                    // 前后都到位，停止
                    RamData.run_begin = 0;  // order_stop
                    Motor_RunZ_stop();
                } else if ((g_IO.StraightPostion1 == postion_touch_off) && (g_IO.StraightPostion2 == postion_touch_off)) {
                    if ((g_IO.Hole_math_X == 0) && (g_IO.Hole_math_Y == 0)) {
                        RamData.run_begin = 0;  // order_stop
                        Motor_RunZ_stop();
                    }
                }
            } else if (RamData.web_location == 0) {  // 定位功能关闭
                if (++RamData.web_ctr_run_tm < 200) {  // 10秒 (200 * 50ms)
                    app_show_data[12] = 1;
                    RamData.run_begin = order_no1;  // order_no1
                    Motor_RunZ_Low(4);  // 前低速
                } else {
                    app_show_data[12] = 0;
                    RamData.run_begin = order_no1;  // order_stop
                    Motor_RunZ_stop();
                }
            }

            // 网络超时保护
            if (++press_count >= PRESS_TIMEOUT) {
                press_count = 0;
                RamData.run_begin = 0;
                app_show_data[12] = 0;
                Motor_RunZ_stop();
            }
        }
    }
}

/**
 * @brief 处理直行后动作
 * 参考 g_web_data.c 中的 move_Sback_action
 */
static void process_Sback_action(void)
{
    // 只在值变化时才处理
    if (g_web_data.Sback != last_Sback) {
        last_Sback = g_web_data.Sback;        

        switch (g_web_data.Sback) {
            case 0:  // 松开
                press_count = 0;
                RamData.run_begin = 0;  // order_stop
                app_show_data[13] = 0;
                Motor_RunZ_stop();
                break;

            case 1:  // 按下
            	Clear_Scan_Data();
                if(RamData.jack_dir == 1) break; //非横行状态时可动
                press_count = 0;
                if (RamData.web_location == 1) {  // 定位功能开启
                    app_show_data[13] = 1;
                    if ((g_IO.StraightPostion1 == postion_touch_on) && (g_IO.StraightPostion2 == postion_touch_on)) {
                        RamData.run_begin = 0;  // order_stop
                        Motor_RunZ_stop();
                    } else if ((g_IO.StraightPostion1 == postion_touch_off) && (g_IO.StraightPostion2 == postion_touch_off)) {
                        if ((g_IO.Hole_math_X == 0) && (g_IO.Hole_math_Y == 0)) {
                            RamData.run_begin = 0;  // order_stop
                            Motor_RunZ_stop();
                        } else {
                            RamData.run_begin = order_no1;  // order_no1
                            Motor_RunZ_Low(1);  // 后
                        }
                    } else {
                        RamData.run_begin = order_no1;  // order_no1
                        Motor_RunZ_Low(1);  // 后
                    }
                } else if (RamData.web_location == 0) {  // 定位功能关闭
                    RamData.web_ctr_run_tm = 0;
                    app_show_data[13] = 1;
                    RamData.run_begin = 0;  // order_no1
                    Motor_RunZ_Low(3);  // 后低速
                }
                break;
            default:
                break;
        }
    } else {
        // 值未变化，处理持续按下的逻辑
        if (g_web_data.Sback == 1) {
            if (RamData.web_location == 1) {  // 定位功能开启
                app_show_data[13] = 1;
                if ((g_IO.StraightPostion1 == postion_touch_on) && (g_IO.StraightPostion2 == postion_touch_on)) {
                    RamData.run_begin = 0;  // order_stop
                    Motor_RunZ_stop();
                } else if ((g_IO.StraightPostion1 == postion_touch_off) && (g_IO.StraightPostion2 == postion_touch_off)) {
                    if ((g_IO.Hole_math_X == 0) && (g_IO.Hole_math_Y == 0)) {
                        RamData.run_begin = 0;  // order_stop
                        Motor_RunZ_stop();
                    }
                }
            } else if (RamData.web_location == 0) {  // 定位功能关闭
                if (++RamData.web_ctr_run_tm < 200) {
                    app_show_data[13] = 1;
                    RamData.run_begin = order_no1;  // order_no1
                    Motor_RunZ_Low(3);  // 后低速
                } else {
                    app_show_data[13] = 0;
                    RamData.run_begin = order_no1;  // order_stop
                    Motor_RunZ_stop();
                }
            }

            // 网络超时保护
            if (++press_count >= PRESS_TIMEOUT) {
                press_count = 0;
                RamData.run_begin = 0;
                app_show_data[13] = 0;
                Motor_RunZ_stop();
            }
        }
    }
}


/**
 * @brief 处理横行左动作
 */
static void process_Cleft_action(void)
{
    // 只在值变化时才处理
    if (g_web_data.Cleft != last_Cleft) {
        last_Cleft = g_web_data.Cleft;

        switch (g_web_data.Cleft) {
            case 0:  // 松开
                press_count = 0;
                RamData.run_begin = 0;  // order_stop
                app_show_data[14] = 0;
                Motor_RunH_stop();
                break;

            case 1:  // 按下
            	Clear_Scan_Data();
                if(RamData.jack_dir != 1) break; //横行状态时可动
                press_count = 0;
                if (RamData.web_location == 1) {  // 定位功能开启
                    app_show_data[14] = 1;
                    if ((g_IO.CrossLeft == postion_touch_on) && (g_IO.CrossRight == postion_touch_on)) {
                        RamData.run_begin = 0;  // order_stop
                        Motor_RunH_stop();
                    } else {
                        RamData.run_begin = order_no1;  // order_no1
                        Motor_RunH_Low(2);  // 左
                    }
                } else if (RamData.web_location == 0) {  // 定位功能关闭
                    RamData.web_ctr_run_tm = 0;
                    app_show_data[14] = 1;
                    RamData.run_begin = order_no1;  // order_no1
                    Motor_RunH_Low(4);  // 左低速
                }
                break;
            default:
                break;
        }
    } else {
        // 值未变化，处理持续按下的逻辑
        if (g_web_data.Cleft == 1) {
            if (RamData.web_location == 1) {  // 定位功能开启
                app_show_data[14] = 1;
                if ((g_IO.CrossLeft == postion_touch_on) && (g_IO.CrossRight == postion_touch_on)) {
                    RamData.run_begin = 0;  // order_stop
                    Motor_RunH_stop();
                }
            } else if (RamData.web_location == 0) {  // 定位功能关闭
                if (++RamData.web_ctr_run_tm < 200) {
                    app_show_data[14] = 1;
                    RamData.run_begin = order_no1;  // order_no1
                    Motor_RunH_Low(4);  // 左低速
                } else {
                    app_show_data[14] = 0;
                    RamData.run_begin = 0;  // order_stop
                    Motor_RunH_stop();
                }
            }

            // 网络超时保护
            if (++press_count >= PRESS_TIMEOUT) {
                press_count = 0;
                RamData.run_begin = 0;
                app_show_data[14] = 0;
                Motor_RunH_stop();
            }
        }
    }
}

/**
 * @brief 处理横行右动作
 */
static void process_Cright_action(void)
{
    // 只在值变化时才处理
    if (g_web_data.Cright != last_Cright) {
        last_Cright = g_web_data.Cright;

        switch (g_web_data.Cright) {
            case 0:  // 松开
                press_count = 0;
                RamData.run_begin = 0;  // order_stop
                app_show_data[15] = 0;
                Motor_RunH_stop();
                break;

            case 1:  // 按下
                Clear_Scan_Data();
                if(RamData.jack_dir != 1) break; //横行状态时可动
                press_count = 0;
                if (RamData.web_location == 1) {  // 定位功能开启
                    app_show_data[15] = 1;
                    if ((g_IO.CrossLeft == postion_touch_on) && (g_IO.CrossRight == postion_touch_on)) {
                        RamData.run_begin = 0;  // order_stop
                        Motor_RunH_stop();
                    } else {
                        RamData.run_begin = order_no1;  // order_no1
                        Motor_RunH_Low(1);  // 右
                    }
                } else if (RamData.web_location == 0) {  // 定位功能关闭
                    RamData.web_ctr_run_tm = 0;
                    app_show_data[15] = 1;
                    RamData.run_begin = order_no1;  // order_no1
                    Motor_RunH_Low(3);  // 右低速
                }
                break;
            default:
                break;
        }
    } else {
        // 值未变化，处理持续按下的逻辑
        if (g_web_data.Cright == 1) {
            if (RamData.web_location == 1) {  // 定位功能开启
                app_show_data[15] = 1;
                if ((g_IO.CrossLeft == postion_touch_on) && (g_IO.CrossRight == postion_touch_on)) {
                    RamData.run_begin = 0;  // order_stop
                    Motor_RunH_stop();
                }
            } else if (RamData.web_location == 0) {  // 定位功能关闭
                if (++RamData.web_ctr_run_tm < 200) {
                    app_show_data[15] = 1;
                    RamData.run_begin = order_no1;  // order_no1
                    Motor_RunH_Low(3);  // 右低速
                } else {
                    app_show_data[15] = 0;
                    RamData.run_begin = 0;  // order_stop
                    Motor_RunH_stop();
                }
            }

            // 网络超时保护
            if (++press_count >= PRESS_TIMEOUT) {
                press_count = 0;
                RamData.run_begin = 0;
                app_show_data[15] = 0;
                Motor_RunH_stop();
            }
        }
    }
}

/**
 * @brief 处理直行/横行动作
 */
static void process_straight_cross_action(void)
{
    // 处理直行
    if (g_web_data.straight != last_straight) 
    {
        last_straight = g_web_data.straight;

        switch (g_web_data.straight) {
            case 0:  // 松开
                press_count = 0;
                motor_jacking_stop();
                break;
            case 1:  // 直行
                press_count = 0;
//                LOG_DEBUG("straight action\n");
                motor_jacking_front(0);  // 直行
                break;
            default:
                break;
        }
    } else {
        // 值未变化，处理持续按下的逻辑
        if (g_web_data.straight == 1) {
            motor_jacking_front(0);
//            LOG_DEBUG("web控制: 直行\n");
            // 网络超时保护
            if (++press_count >= PRESS_TIMEOUT) {
                press_count = 0;
                motor_jacking_stop();
            }
        }
    }

    // 处理横行
    if (g_web_data.cross != last_cross) 
    {
        last_cross = g_web_data.cross;

        switch (g_web_data.cross) {
            case 0:  // 松开
                press_count = 0;
                motor_jacking_stop();
                break;
            case 1:  // 横行
                press_count = 0;
                motor_jacking_cross();
                break;
            default:
                break;
        }
    } else {
        // 值未变化，处理持续按下的逻辑
        if (g_web_data.cross == 1) {
            motor_jacking_cross();
            // 网络超时保护
            if (++press_count >= PRESS_TIMEOUT) {
                press_count = 0;
                motor_jacking_stop();
            }
        }
    }
}

/**
 * @brief 处理举起动作
 */
static void process_up_action(void)
{
    // 只在值变化时才处理
    if (g_web_data.up != last_up) {
        last_up = g_web_data.up;

        switch (g_web_data.up) {
            case 0:  // 松开
                press_count = 0;
                motor_jacking_stop();
                break;
            case 1:  // 举起
                press_count = 0;
                if (RamData.jack_dir != 0) {
                    motor_jacking_put();  // 放下
                } else {
                    motor_jacking_go_up();  // 举起
                }
                break;
            default:
                break;
        }
    } else {
        // 值未变化，处理持续按下的逻辑
        if (g_web_data.up == 1) {
            if (RamData.jack_dir != 0) {
                motor_jacking_put();  // 放下
            } else {
                motor_jacking_go_up();  // 举起
            }
            // 网络超时保护
            if (++press_count >= PRESS_TIMEOUT) {
                press_count = 0;
                motor_jacking_stop();
            }
        }
    }
}

void move_show_Postion(void)
{
    if((RamData.jack_location != 7) && (RamData.jack_location!=8) && (RamData.jack_location!=9))
	{
        if(RamData.jack_dir == 1)
        {
            app_show_data[19] = 1; //横行
        } else {
            app_show_data[19] = 0; //横行
        }

        if(RamData.jack_dir == 2)
        {
            app_show_data[18] = 1; //直行
        } else {
            app_show_data[18] = 0; //直行
        }

        if(RamData.jack_dir == 3)
        {
            app_show_data[22] = 1; //取货
        } else {
            app_show_data[22] = 0; //取货
        }
    }

    if((g_IO.StraightPostion1 == postion_touch_on) && (g_IO.StraightPostion2 == postion_touch_on)) //前后都到位
    {
        app_show_data[8] = 1; //直行位置前图标亮
        app_show_data[9] = 1; //直行位置后图标亮
    }
    else if((g_IO.StraightPostion1 == postion_touch_off) && (g_IO.StraightPostion2 == postion_touch_on)) //前未 后到
    {
        app_show_data[8] = 0; //直行位置前图标亮
        app_show_data[9] = 1;
    }
    else if((g_IO.StraightPostion1 == postion_touch_on) && (g_IO.StraightPostion2 == postion_touch_off)) //前到，后未
    {
        app_show_data[8] = 1;
        app_show_data[9] = 0;
    }
    else if((g_IO.StraightPostion1 == postion_touch_off) && (g_IO.StraightPostion2 == postion_touch_off)) //前后都未
    {
        if((g_IO.Hole_math_X == 0) && (g_IO.Hole_math_Y == 0)) //前后都到位
        {
            if(RamData.jack_dir == 2 || RamData.jack_dir == 3) //直行状态下闪烁显示
            {
                if((++sensor_time_cnt) % 10 == 0)
                {
                    sensor_time_cnt = 0;
                    if(app_show_data[8] != app_show_data[9])
                    {
                        app_show_data[8] = app_show_data[9];
                    }
                    app_show_data[8] = !app_show_data[8];
                    app_show_data[9] = !app_show_data[9];
                }
            } else
            {
//                app_show_data[8] = 1; //直行位置前图标亮
//                app_show_data[9] = 1; //直行位置后图标亮
            }

        }
        else if((g_IO.Hole_math_X == 0) && (g_IO.Hole_math_Y == 1)) //前未 后到
        {
            if((++sensor_time_cnt) % 10 == 0)
            {
                sensor_time_cnt = 0;
                app_show_data[8] = !app_show_data[8];
            }
            app_show_data[9] = 0;

//                app_show_data[8] = 1; //直行位置前图标亮
//                app_show_data[9] = 0;
        }
        else if((g_IO.Hole_math_X == 1) && (g_IO.Hole_math_Y == 0)) //前到，后未
        {
            if((++sensor_time_cnt) % 10 == 0)
            {
                sensor_time_cnt = 0;
                app_show_data[9] = !app_show_data[9];
            }
            app_show_data[8] = 0;


//                app_show_data[8] = 0;
//                app_show_data[9] = 1;
        }
        else if((g_IO.Hole_math_X == 1) && (g_IO.Hole_math_Y == 1)) //前后都未
        {
            app_show_data[8] = 0;
            app_show_data[9] = 0;
        }
    }
    if((g_IO.CrossLeft == postion_touch_on) && (g_IO.CrossRight == postion_touch_on)) //左右都到位
    {
        app_show_data[10] = 1;
        app_show_data[11] = 1;
    }
    else if((g_IO.CrossLeft == postion_touch_off) && (g_IO.CrossRight == postion_touch_off)) //左右都未
    {
        app_show_data[10] = 0;
        app_show_data[11] = 0;
    }
    else if((g_IO.CrossLeft == postion_touch_off) && (g_IO.CrossRight == postion_touch_on)) //左未 右到
    {
        app_show_data[10] = 0;
        app_show_data[11] = 1;
    }
    else if((g_IO.CrossLeft == postion_touch_on) && (g_IO.CrossRight == postion_touch_off)) //左到，右未
    {
        app_show_data[10] = 1;
        app_show_data[11] = 0;
    }
}

void sensor(void)
{
//光电全显示
	if(g_IO.ElevatorFront == 1){ //前提升机
		app_show_data[52] = 1;	
	}else{
		app_show_data[52] = 0;
	}
	if(g_IO.ElevatorBack == 1){ //后提升机
		app_show_data[53] = 1;	
	}else{
		app_show_data[53] = 0;
	}
	if(g_IO.Front_thing == 1){ //前托盘
		app_show_data[55] = 1;//原上小
	}else{
		app_show_data[55] = 0;
	}
	
	if(g_IO.Back_thing == 1){ //后托盘检
		app_show_data[54] = 1;//原下小
	}else{
		app_show_data[54] = 0;
	}
	
	if(g_IO.Rise_F_D == 1){ //前顶升原点
		app_show_data[56] = 1;	
	}else{
		app_show_data[56] = 0;
	}
	if(g_IO.Rise_F_M == 1){ //中间接近开关
		app_show_data[57] = 1;	
	}else{
		app_show_data[57] = 0;
	}
	if(g_IO.Hole_math_X == 1){ //前数孔
		app_show_data[58] = 1;	
	}else{
		app_show_data[58] = 0;
	}
	if(g_IO.Hole_math_Y == 1){ //后数孔
		app_show_data[59] = 1;	
	}else{
		app_show_data[59] = 0;
	}
}

unsigned char stop_state;
void err_urgency_check(void)  //手动状态下检查电源
{

    // 当前测试车与 shuttle-本地任务 对齐，暂不启用 IO 外部急停电平检测（盛央现场车接常闭急停时恢复）：
    //    if(g_IO.EmergStop == 0) //外部急停按下
    //    {
    //        stop_state = 1;
    //        // g_web_data.activate=0; //激活失效
    //        activate_flag = 0;     //控制激活图标变红
    //    }
    //    else if((g_IO.EmergStop == 1) && (stop_state == 1)) //外部正常
    //    {
    //        stop_state = 0;
    //        // clear_action();
    //    }


    if(g_web_data.stop == 1 ) //网页急停
    {
        stop_state = 2;
    }
    else if((g_web_data.stop == 0) && (stop_state == 2)) //网页松开急停
    {
        stop_state = 0;
        // RamData.run_begin=order_stop;
    }
    if((stop_state == 1) || (stop_state == 2)) //更新按钮颜色
    {
        g_web_data.web_stop = 1;
        // RamData.run_begin=order_stop;
        // g_web_data.activate=0; //激活失效
        if(RamData.jack_dir == 1){
			RamData.jack_location = 7;
		}else if(RamData.jack_dir == 2){
			RamData.jack_location = 8;
		}else if(RamData.jack_dir == 3){
			RamData.jack_location = 9;
		}
		RamData.jack_dir = 0;	
        RamData.jack_init_flag = 0;
		RamData.run_motor_state = 0;	
		RamData.jack_motor_state = 0;        
    }
    else if(stop_state == 0)
    {
        g_web_data.web_stop = 0;
    }
    app_show_data[29] = g_web_data.web_stop;

    if(g_web_data.web_stop==0) //急停状态判断
	{
		RamData.urgency_cnt = 0;	 	
		RamData.gd_relay = 1;//供电
	}else
    {
		if(g_web_data.web_stop == 1)
    	{
			if(++RamData.urgency_cnt<2)
			{      
				return;
			}
    	}  
    	RamData.urgency_cnt = 0;		
		Err_movestop = 1;
		RamData.gd_relay = 0;//断电
		RamData.run_begin=order_stop;

	}           

}

void show_jack_position()
{
    switch(RamData.jack_location) 
    {
        case 7: //急停后处于横行指示
            if((++RamData.TimeCnt) % 10 == 0)
            {
                RamData.TimeCnt = 0;
                app_show_data[19] = !app_show_data[19];
            }
            break;
        case 8:
            if((++RamData.TimeCnt) % 10 == 0)
            {
                RamData.TimeCnt = 0;
                app_show_data[18] = !app_show_data[18];
            }
            break;
        case 9:
            if((++RamData.TimeCnt) % 10 == 0)
            {
                RamData.TimeCnt = 0;
                app_show_data[22] = !app_show_data[22];
            }				
            break;
        default:
            break;
    }
}

void process_activate_action(void)
{
    // 对齐 shuttle-本地任务-vis：去掉 last_activate 边沿锁死，避免急停或初次未就绪后无法重新激活
    switch (g_web_data.activate)
    {
        case 0:
            app_show_data[31] = 0;
            break;
        case 1:
            if (activate_flag == 0)
            {
                activate_flag = 1;
                motor_can_wakeup();
                usleep(5000);
                motor_enble(1, ZrunID);
                usleep(5000);
                motor_enble(1, HrunID);
                usleep(5000);
                motor_enble(1, JackID);
                LOG_DEBUG("执行activate\n");
            }
            // app_show_data[31] = 1;
            break;
        default:
            break;
    }

}

void process_reset_action(void)
{
	if(g_web_data.reset != last_reset)
	{
        last_reset = g_web_data.reset;
		switch (g_web_data.reset)
		{
			
			case 0 :
				app_show_data[45] = 0; //网页复位图标灭
				break;
			case 1 :
				app_show_data[45] = 1;                 
				clear_errflag();//清错误字及各标志位
				break;        
			default:
				break;
		}
	}


}


void process_run_all_map_action(void)
{
	if(g_web_data.run_all_map != last_run_all_map)
	{
        last_run_all_map = g_web_data.run_all_map;
		switch (g_web_data.run_all_map)
		{			
			case 0 :
				RamData.run_all_map = 0;
				break;
			case 1 :
				RamData.run_all_map = 1;
				break;        
			default:
				break;
		}
	}    

}



static void Updata_Show_Data(void)
{
    int actual_web_mode;

    //激活
    if(g_can_data.Zrunenable && g_can_data.Jackenable && activate_flag==1)
    {
        app_show_data[31] = 1;
    }else 
    {
         app_show_data[31] = 0;
    }

    // 同步扫码数据
	app_show_data[90] = g_scan_data.property+0x30;
    app_show_data[91] = g_scan_data.x/100+0x30;
    app_show_data[92] = g_scan_data.x/10+0x30;
    app_show_data[93] = g_scan_data.x%10+0x30;
    app_show_data[94] = g_scan_data.y/100+0x30;
    app_show_data[95] = g_scan_data.y/10+0x30;
    app_show_data[96] = g_scan_data.y%10+0x30;    
    app_show_data[97] = g_scan_data.z/100+0x30;
    app_show_data[98] = g_scan_data.z/10+0x30;
    app_show_data[99] = g_scan_data.z%10+0x30;

    // 每周期按真实 web_mode 同步网页模式显示，避免异常降手动后仍显示“自动”
    pthread_mutex_lock(&RamData_mutex);
    actual_web_mode = (RamData.web_mode == 1) ? 1 : 0;
    pthread_mutex_unlock(&RamData_mutex);
    app_show_data[30] = (unsigned char)actual_web_mode;

    //报给热力图的坐标和遍历标志位
    app_show_data[100] = RamData.TP_target_point[0];
    app_show_data[101] = RamData.TP_target_point[1];
    app_show_data[102] = RamData.TP_target_point[2];
    app_show_data[103] = RamData.run_all_map;
    //同步雷达数据
    if(RamData.run_begin==order_run_front || RamData.run_begin==order_run_Cross)
    {
        if(avoid_obstacle.dir == TF_front) //前
        {
            app_show_data[110] = avoid_obstacle.dist_mm>>8;
            app_show_data[111] = avoid_obstacle.dist_mm;
            app_show_data[112] = 0;
            app_show_data[113] = 0; 
            app_show_data[114] = 0;
            app_show_data[115] = 0;
            app_show_data[116] = 0;
            app_show_data[117] = 0;
            // LOG_INFO("更新前雷达值：app_show_data[110]=%d app_show_data[111]=%d\n",app_show_data[110],app_show_data[111]);             
        }else if(avoid_obstacle.dir == TF_back) //后
        {
            app_show_data[110] = 0;
            app_show_data[111] = 0;         
            app_show_data[112] = avoid_obstacle.dist_mm>>8;
            app_show_data[113] = avoid_obstacle.dist_mm;
            app_show_data[114] = 0;
            app_show_data[115] = 0;
            app_show_data[116] = 0;
            app_show_data[117] = 0;         
            // LOG_INFO("更新后雷达值：app_show_data[112]=%d app_show_data[113]=%d\n",app_show_data[112],app_show_data[113]);             

        }else if(avoid_obstacle.dir == TF_left_F) //左
        {
            app_show_data[110] = 0;
            app_show_data[111] = 0;   
            app_show_data[112] = 0;
            app_show_data[113] = 0;              
            app_show_data[114] = avoid_obstacle.dist_mm>>8;
            app_show_data[115] = avoid_obstacle.dist_mm;
            app_show_data[116] = 0;
            app_show_data[117] = 0;        
        }else if(avoid_obstacle.dir == TF_right_F)
        {
            app_show_data[110] = 0;
            app_show_data[111] = 0;   
            app_show_data[112] = 0;
            app_show_data[113] = 0;              
            app_show_data[114] = 0;
            app_show_data[115] = 0;
            app_show_data[116] = avoid_obstacle.dist_mm>>8;
            app_show_data[117] = avoid_obstacle.dist_mm;          
        }
    }


    app_show_data[24] = (FlashInfo.TCP_UDP_type==0)?1:0;   // TCP-Server
    app_show_data[25] = (FlashInfo.TCP_UDP_type==2)?1:0;;   // TCP-Client
    app_show_data[26] = 0;      // UDP    

    //更新驱动器报警代码
	app_show_data[80]=(g_can_data.Zrunalarm&0xFF00)>>8;
	app_show_data[81]=(g_can_data.Zrunalarm&0x00FF);
	app_show_data[82]=(g_can_data.Jackalarm&0xFF00)>>8;
	app_show_data[83]=(g_can_data.Jackalarm&0x00FF);

    // 同步错误状态
    pthread_mutex_lock(&RamData_mutex);
    for (int i = 0; i < 15 && i < sizeof(RamData.Err_state); i++) 
    {
        app_show_data[60 + i] = RamData.Err_state[i];
    }
    //报警图标
    if(RamData.err_total == 1)
    {
        app_show_data[44] = 1;
        Err_Flash = 1;
    }else
    {
        app_show_data[44] = 0;
    }
    pthread_mutex_unlock(&RamData_mutex);
    // 同步小车编号
    app_show_data[48] = (FlashInfo.board_id >> 8) & 0xFF;  // 高位
    app_show_data[49] = FlashInfo.board_id & 0xFF;         // 低位   
    app_show_data[120] = app_show_data[48];
    app_show_data[121] = app_show_data[49];
    //同步小车直行加速度
    app_show_data[122] = (int)(FlashInfo.run_a1 * 10);
    app_show_data[50] = app_show_data[122];
    //同步小车横行加速度
    app_show_data[123] = (int)(FlashInfo.runH_a1 * 10);
    app_show_data[51] = app_show_data[123];
    //横行电机旋转圈数
    app_show_data[124] = ((int)FlashInfo.flex_DD >> 16) & 0xFF;
    app_show_data[125] = ((int)FlashInfo.flex_DD >> 8) & 0xFF;
    app_show_data[126] = ((int)FlashInfo.flex_DD) & 0xFF;

    //远端服务器地址
    app_show_data[127] = FlashInfo.remoteip[0];
    app_show_data[128] = FlashInfo.remoteip[1];
    app_show_data[129] = FlashInfo.remoteip[2];
    app_show_data[130] = FlashInfo.remoteip[3];
    app_show_data[55] = app_show_data[127];
    app_show_data[56] = app_show_data[128];
    app_show_data[57] = app_show_data[129];
    app_show_data[58] = app_show_data[130];

    //直行减速度
    app_show_data[131] = (int)(FlashInfo.run_a2 * 10);
//    app_show_data[59] = app_show_data[131];
    //横行减速度
    app_show_data[132] = (int)(FlashInfo.runH_a2 * 10);
    //切直行电机旋转圈数 flex_DD
    app_show_data[133] = ((int)FlashInfo.flex_SD >> 16) & 0xFF;
    app_show_data[134] = ((int)FlashInfo.flex_SD >> 8) & 0xFF;
    app_show_data[135] = ((int)FlashInfo.flex_SD) & 0xFF;
    //udp_rev_port 远端接收端口号
    app_show_data[136] = (FlashInfo.udp_rev_port >> 8) & 0xFF;
    app_show_data[137] = FlashInfo.udp_rev_port & 0xFF;
    //runZ_mix_adc 直行定位速度 (前端除以10000)
    {
        int val = (int)(FlashInfo.runZ_mix_adc * 10000);
        app_show_data[138] = (val >> 8) & 0xFF;
        app_show_data[139] = val & 0xFF;
    }
    //runH_mix_adc 横行定位速度 (前端除以10000)
    {
        int val = (int)(FlashInfo.runH_mix_adc * 10000);
        app_show_data[140] = (val >> 8) & 0xFF;
        app_show_data[141] = val & 0xFF;
    }
    //flex_SD_put 举起脉冲数
    {
        int val = (int)FlashInfo.flex_SD_put;
        app_show_data[142] = (val >> 16) & 0xFF;
        app_show_data[143] = (val >> 8) & 0xFF;
        app_show_data[144] = val & 0xFF;
    }
    //udp_demo_port 远端上传端口号
    app_show_data[145] = (FlashInfo.udp_demo_port >> 8) & 0xFF;
    app_show_data[146] = FlashInfo.udp_demo_port & 0xFF;
    //speedS 直行点动转速
    app_show_data[147] = (int)(FlashInfo.speedS * 10);
    //speedC 横行点动转速
    app_show_data[148] = (int)(FlashInfo.speedC * 10);
    //跑Java脚本/接rcs系统 flex_s_omore
    app_show_data[153] = (int)FlashInfo.flex_s_omore;
    //run_Vmax 直行最大速度
    app_show_data[154] = (int)(FlashInfo.run_Vmax * 10);
    //runH_Vmax 横行最大速度
    app_show_data[155] = (int)(FlashInfo.runH_Vmax * 10);
    //提升机检测 flex_Up_DD
    app_show_data[156] = (int)FlashInfo.flex_Up_DD;
    //DvalueS 直行编码器容差值
    {
        int val = (int)FlashInfo.DvalueS;
        app_show_data[157] = (val >> 8) & 0xFF;
        app_show_data[158] = val & 0xFF;
    }
    //DvalueC 横行编码器容差值
    {
        int val = (int)FlashInfo.DvalueC;
        app_show_data[159] = (val >> 8) & 0xFF;
        app_show_data[160] = val & 0xFF;
    }
    //jiaozheng RFID扫码矫正
    // app_show_data[161] = (int)FlashInfo.jiaozheng;
    //pos_k 直行编码器修正系数 (前端除以100000，162位判断正负)
    {
        int val = (int)(FlashInfo.pos_k * 100000);
        app_show_data[162] = (val < 0) ? 0 : 1;  // 符号位
        int abs_val = abs(val);
        app_show_data[163] = (abs_val >> 16) & 0xFF;
        app_show_data[164] = (abs_val >> 8) & 0xFF;
        app_show_data[165] = abs_val & 0xFF;
    }
    //pos_k_H 横行编码器修正系数 (前端除以100000，166位判断正负)
    {
        int val = (int)(FlashInfo.pos_k_H * 100000);
        app_show_data[166] = (val < 0) ? 0 : 1;  // 符号位
        int abs_val = abs(val);
        app_show_data[167] = (abs_val >> 16) & 0xFF;
        app_show_data[168] = (abs_val >> 8) & 0xFF;
        app_show_data[169] = abs_val & 0xFF;
    }
    //runZ_s0 直行重载位移系数
    {
        int val = (int)(FlashInfo.runZ_s0 * 10000);
        app_show_data[172] = (val >> 16) & 0xFF;
        app_show_data[173] = (val >> 8) & 0xFF;
        app_show_data[174] = val & 0xFF;
    }
    //runH_s0 横行重载系数设置
    {
        int val = (int)(FlashInfo.runH_s0 * 10000);
        app_show_data[175] = (val >> 16) & 0xFF;
        app_show_data[176] = (val >> 8) & 0xFF;
        app_show_data[177] = val & 0xFF;
    }
    //runH_s 顶升电机最大转速
    app_show_data[178] = ((int)FlashInfo.runH_s >> 8) & 0xFF;
    app_show_data[179] = (int)FlashInfo.runH_s & 0xFF;
    
    //直行里程 (前端除以100)
    {
        int val = (int)(FlashInfo.Mileage * 100);
        app_show_data[191] = (val >> 24) & 0xFF;
        app_show_data[192] = (val >> 16) & 0xFF;
        app_show_data[193] = (val >> 8) & 0xFF;
        app_show_data[194] = val & 0xFF;
    }
    //横行里程 (前端除以100)
    {
        int val = (int)(FlashInfo.HMileage * 100);
        app_show_data[195] = (val >> 24) & 0xFF;
        app_show_data[196] = (val >> 16) & 0xFF;
        app_show_data[197] = (val >> 8) & 0xFF;
        app_show_data[198] = val & 0xFF;
    }
     //直行-横行切换次数
    {
        int val = (int)(FlashInfo.runZ_down );
//        val = 905;
        app_show_data[199] = (val >> 24) & 0xFF;
        app_show_data[200] = (val >> 16) & 0xFF;
        app_show_data[201] = (val >> 8) & 0xFF;
        app_show_data[202] = val & 0xFF;
        
    }
    //取放货次数
    {

        int val = (int)(FlashInfo.flex_num );
//        val = 900;
        app_show_data[188] = (val & 0xFF0000) >> 16;
        app_show_data[189] = (val & 0xFF00) >> 8;
        app_show_data[190] = (val & 0xFF);

    }
    //直行-举起切换次数
    {

        int val = (int)(FlashInfo.runZ_keep );
//        val = 901;
        app_show_data[203] = (val >> 24) & 0xFF;
        app_show_data[204] = (val >> 16) & 0xFF;
        app_show_data[205] = (val >> 8) & 0xFF;
        app_show_data[206] = val & 0xFF;

    }
    //横行-举起切换次数
    {

        int val = (int)(FlashInfo.runH_keep );
//        val = 902;
        app_show_data[207] = (val >> 24) & 0xFF;
        app_show_data[208] = (val >> 16) & 0xFF;
        app_show_data[209] = (val >> 8) & 0xFF;
        app_show_data[210] = val & 0xFF;

    }
    //顶升编码器数值
    {
        if(CANS.Jack < 0){
            app_show_data[218] = 0;
        }else{
             app_show_data[218] = 1;
        }
        u_int32_t  val = (u_int32_t )(CANS.Jack);
    //    val = 903;
        app_show_data[211] =  (val >> 16) & 0xFF;
        app_show_data[212] = (val >> 8) & 0xFF;
        app_show_data[213] = val & 0xFF;
    }
    //RFID 码值
    {   
        app_show_data[149] = g_scan_data.property;
        app_show_data[150] = g_scan_data.x;
        app_show_data[151] = g_scan_data.y;
        app_show_data[152] = g_scan_data.z;    
    }
    app_show_data[250] = FlashInfo.close_hole_location<<5 | FlashInfo.factorytest_mode<<4 | FlashInfo.HCollision_mode<<3 | FlashInfo.ZCollision_mode<<2 | FlashInfo.HCorrection_mode<<1 |FlashInfo.ZCorrection_mode;
    //tcp-client 图标颜色
    if(FlashInfo.TCP_UDP_type == 0)
    {
        app_show_data[24] = 1;
        app_show_data[25] = 0;
        app_show_data[26] = 0;
    }else if(FlashInfo.TCP_UDP_type == 1)
    {
        app_show_data[24] = 0;
        app_show_data[25] = 1;
        app_show_data[26] = 0;
    }
    
    //直行编码器值
    {	  
        if(CANS.Zrun < 0 )
        {
            app_show_data[180]=0;  //符号位
        }else
        {
            app_show_data[180]=1;  //符号位
        }
        app_show_data[181] = ((int)fabs(g_can_data.Zrun*100)&0xFF0000)>>16;		
        app_show_data[182] = ((int)fabs(g_can_data.Zrun*100)&0xFF00)>>8;
        app_show_data[183] = ((int)fabs(g_can_data.Zrun*100)&0xFF);			
            
    }   
    //横行编码器值 
    {	
        if( CANS.Hrun < 0 )
        {
            app_show_data[184]=0;  //符号位
        }
        else
        {
            app_show_data[184]=1;  //符号位
        }
        app_show_data[185] = ((int)fabs(g_can_data.Hrun*100)&0xFF0000)>>16;		
        app_show_data[186] = ((int)fabs(g_can_data.Hrun*100)&0xFF00)>>8;
        app_show_data[187] = ((int)fabs(g_can_data.Hrun*100)&0xFF);								
    }
    //电池电量
    app_show_data[50] = g_battery_data.percentage / 10; //锂电池电压
    app_show_data[51] = (g_battery_data.percentage % 10) ;

    //电池充电图标
    if(RamData.run_begin == 0)  //空闲状态
	{
		if(g_battery_data.current > 50 && g_battery_data.current < 300) //电流5A-30A之间，在充电
		{
			app_show_data[42] = 1;//电池充电图标
			
		}else
		{
			app_show_data[42] = 0;//电池充电图标
		}
	}else
	{
		app_show_data[42] = 0;//电池充电图标
	}

    //电池最大压差
    app_show_data[214] = g_battery_data.cell_max_v_difference>>8;
    app_show_data[215] = g_battery_data.cell_max_v_difference;
    //电池温度
    app_show_data[216] = (g_battery_data.max_temp/10)>>8;
    app_show_data[217] = (g_battery_data.max_temp/10);
    memset(&app_show_data[219], 0, 31);

    sensor();
    move_show_Postion(); 
}

void LED_Change(void)
{
    switch(RamData.led_state)
    {
    case 1:   //  告警
		// bee_on();
		show_jack_position();
		// show_red_light();
        RamData.gd_buzzer = 1;
        RamData.gd_led = 0;

        break;
    case 2: //自动
//		show_green_light();
        RamData.gd_led = 1;
        break;
    case 3: //手动
		// bee_off();
		show_jack_position();
		// show_purple_light();        
        RamData.gd_led = 3; 
        RamData.gd_buzzer = 0;
        break;
    case 4: //手转自
        // if((RamData.TimeCnt) % 2 == 0) //绿闪 500ms
        // {
        //     RamData.TimeCnt = 0;
        //     show_dark_light();
        //     RamData.gd_led = 7;
        // }
        // else
        // {
        //     show_green_light();
        //     RamData.gd_led = 1;
        // }
        break;
    case 5:    //电压低
        // bee_off();
		// show_blue_light();
        show_jack_position();
        RamData.gd_buzzer = 0;
        RamData.gd_led = 2;
        break;
    case 6:
		// show_syan_light();//青色，测试动作指令执行时间
        //yellow_led();	//跟随
        break;
    case 7: //充电---黄
		// bee_off();
		// show_yellow_light();
        show_jack_position();
        RamData.gd_buzzer = 0;
        RamData.gd_led = 4;
        break;
    default:
        break;
    }
}

void Err_Check(void)
{
	err_urgency_check();//电源状态
    LED_Change();
	//   check_driveErr();//驱动器报警检测
	//   check_commErr(); //驱动器can通信心跳
	//   err_dino_check(); //激活按钮状态
	  
    switch(RamData.web_mode) //0手动 1自动
    {
		case 0:      //手动状态下
		{
// 			if(RamData.Dac_check_mode)//校正模式
// 			{
// //				RamData.led_state = 7; //白
// 			}
// 			else    //设置模式之外判断告警
			{
				if(RamData.err_total) //有告警
				{
					alarmflag = 1; //系统进入过告警
					app_show_data[44] = 1; //报警图标  三角红
                    click_reset_flag = 0;
//					if(RamData.CapLow) //电压低
//					{
//						RamData.led_state = 5;   //蓝
//					}
//					else
//					{
						RamData.led_state = 1;   //红
//					}
                        if(RamData.encode_adjust_flag==1 || RamData.encode_adjust_flagH==1)
                        {
                            if( motor_run.hrun_v < 0.22f)
                            {
                                Motor_RunZ_stop();	
                            }                            
                        }
//                        RamData.encode_adjust_flag = 0;
//                        RamData.encode_adjust_flagH = 0;
                        
				}
				else             //无告警
				{
					if((alarmflag == 1) && (click_reset_flag == 1)) //进入过告警，未按过复位，无故障下继续红
					{
						app_show_data[44] = 1; //报警图标 三角红
						if(app_show_data[42] == 1) //在充电
						{
							RamData.led_state = 7; //黄
						}	
						else if(RamData.CapLow) //电压低
						{
							RamData.led_state = 5;   //蓝
						}
						else
						{
							RamData.led_state = 1;   //红
						}
					}
					else        //手动状态下无告警
					{
                        click_reset_flag = 0;
						RamData.jack_stop_tm = 0;
						alarmflag = 0; //系统目前无告警
						app_show_data[44] = 0; //报警图标 三角绿
						if(app_show_data[42] == 1) //在充电
						{
							RamData.led_state = 7; //黄
							
						}else if(RamData.CapLow) //电压低
						{
							RamData.led_state = 5;   //蓝
						}
						else
						{
							RamData.led_state = 3;   //粉
						}
					}
				}
			}
            break;
		}

		
		case 1:         //自动
		{
			if(init_OK == 1) //手动切自动成功后
			{
				if(RamData.err_total) //有告警
				{
					alarmflag = 1; //系统进入过告警
					// WebCtl.web_reset = 2; //未复位
					app_show_data[44] = 1; //报警图标  三角红
					RamData.led_state = 1;   //红
					RamData.run_begin=order_stop;
                    RamData.encode_adjust_flag = 0;
                    RamData.encode_adjust_flagH = 0;
					
					if( motor_run.hrun_v < 0.21f)
					{
						Motor_RunZ_stop();	
					}
					if((RamData.jack_dir != 1) && (RamData.jack_dir != 2) && (RamData.jack_dir != 3)) //举升不处于横/直/举
					{						
						if(++RamData.jack_stop_tm >3600) //3分钟还没恢复，断使能，预防长时间无人处理电机过热，使用抱闸 50*10*2*180 = 50*3600
						{
							motor_enble(0,0x600+Jack_ID); //去使能
							RamData.enable_state = 0;
							RamData.jack_dir = 0;
						}else
						{
							motor_stop(2,0x600+Jack_ID); //使能停止
							RamData.jack_dir = 0;
						}					
					}
					
					RamData.jack_pick_put = 0; //
//					if(RamData.CapLow) //电压低
//					{
//						RamData.led_state = 5;   //蓝
//					}
//					else
//					{
						RamData.led_state = 1;   //红
//					}
				}
				else
				{
					RamData.jack_stop_tm = 0;
					alarmflag = 0; //系统目前无告警
					// WebCtl.web_reset = 2; //复位初值
					app_show_data[44] = 0; //报警图标 三角绿
					if(app_show_data[42] == 1) //在充电
					{
						RamData.led_state = 7; //黄
						
					}else if(RamData.CapLow) //电压低
					{
						RamData.led_state = 5;   //蓝
					}
					else 
					{
						RamData.led_state = 2;   //绿
					}
				}
			}
            break;
		}

    default:
        break;
    }
}




/**
 * @brief 处理 Web 控制指令
 * 周期性调用（motor_thread中），根据g_web_data状态执行对应动作
 *
 * 逻辑：
 * 1. 自动模式下，只能执行急停
 * 2. 手动模式下，执行点动动作
 * 3. 网络超时保护：长时间没收到新指令则停止
 * 4. 定位功能：根据光电开关和数孔判断停止
 */

void process_web_control(void)
{
    Err_Check();
    process_run_all_map_action();

    // 1. 急停优先处理（自动和手动都有效）
     if (g_web_data.stop == 1) {
         
         press_count = 0;
         pthread_mutex_lock(&RamData_mutex);
         RamData.run_begin = 0;  // order_stop 
         RamData.web_mode = 0;
         RamData.run_mode = 0;
         pthread_mutex_unlock(&RamData_mutex);        
         Err_movestop = 1;
         Err_MotoAct = 1;
         
         
         app_show_data[29] = 1;  // 急停状态显示
        //  Motor_RunZ_stop();
        //  Motor_RunH_stop();
        //  motor_jacking_stop();

         // 强制取消激活并同步模式边沿，确保解除急停后可重新激活并切回自动（对齐 shuttle-本地任务-vis）
         g_web_data.activate = 0;
         app_show_data[31] = 0;
         activate_flag = 0;
         last_mode = 0;
         g_can_data.Zrunenable = 0;
         g_can_data.Jackenable = 0;

        // 更新状态
        Updata_Show_Data();
        Set_Web_Show_Data(app_show_data,SHOW_DATA_SIZE);
        return;
     }

//    err_urgency_check();

    
    if(RamData.err_total)
    {
        pthread_mutex_lock(&RamData_mutex);
        RamData.web_mode = 0;
        RamData.run_mode = 0;
        pthread_mutex_unlock(&RamData_mutex);
    }

    // 在强制降为手动后再生成网页状态，避免异常期间仍显示“自动”。
    Updata_Show_Data();
	Set_Web_Show_Data(app_show_data,SHOW_DATA_SIZE);
    // 如果处于自动模式，则只允许急停（已处理），其余按钮不允许操作
    if(RamData.web_mode == 1)
    {
        // 保持急停显示一致
        // app_show_data[29] = g_web_data.stop;
        // 不处理激活、手动点动等操作，直接返回
        return;
    }

    // 以下仅在手动模式下执行
    if (RamData.web_mode == 1)
    {
        return;
    }
    process_activate_action();
    process_reset_action();
    // 处理定位、模式切换和各按键动作（仅手动模式）
    process_location_action();
    process_mode_action();
    process_Sforward_action();
    process_Sback_action();
    process_Cleft_action();
    process_Cright_action();
    process_straight_cross_action();
    process_up_action();
    
}


// int main()
// {

//     process_web_control();
//     return 0;
// }

