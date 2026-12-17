

#include "task.h"
#include "local_execution.h"
#include "../common/log.h"


// Mutex初始化/销毁标志(防止重复操作)
static int g_mutex_initialized = 0;
static HDCMDACK   main_to_rcs_data; //传递给rcs的数据
pthread_mutex_t main_to_rcs_data_mutex;

// static void Updata_To_Rcs_Data(HDCMDACK *main_to_rcs_data); // 纯本地模式暂不向 PES 上报，后续兼容 PES 时恢复
static void Sync_Local_Runtime_State(void);
static void Check_Total_Error(void);
static void process_travel_control(void);
// void camera_test(void); // 四相机开机自检，当前双相机测试车暂不启用，后续恢复四相机时取消注释

int Task_IsLocalMode(void)
{
    return 1;
}

int Task_IsLocalExecutionEnabled(void)
{
    return LocalTaskConfig_IsExecutionEnabled();
}


/**
 * 锁初始化
 */
int Init_Mutex(void)
{
    // 防止重复初始化
    if (g_mutex_initialized) {
        LOG_WARN("Mutex already initialized");
        return 0;
    }

    if (pthread_mutex_init(&RamData_mutex, NULL) != 0) {
        LOG_ERROR("Failed to initialize RamData_mutex");
        return -1;
    }

    // run_begin_mutex 由其他模块管理,此处不初始化
    g_mutex_initialized = 1;
    return 0;
}
/**
 * 锁销毁
 */
void Destroy_Mutex(void)
{
    int ret;

    // 防止重复销毁
    if (!g_mutex_initialized) {
        LOG_WARN("Mutex not initialized, skip destroy");
        return;
    }

    // 销毁RamData_mutex
    ret = pthread_mutex_destroy(&RamData_mutex);
    if (ret != 0) {
        LOG_ERROR("pthread_mutex_destroy(RamData_mutex) 失败, 错误码=%d", ret);
    }

    // run_begin_mutex 由其他模块管理,此处不销毁
    g_mutex_initialized = 0;
}


/**
 * @brief 初始化各模块
 */
int Init_Model(void)
{
    int ret = 0;
    Load_Config();
    //FlashInfo.TCP_UDP_type = 2;

    //打印加载的参数值
    //printf("FlashInfo.board_id= %d  FlashInfo.run_Vmax= %f  FlashInfo.flex_SD=%f\n", FlashInfo.board_id, FlashInfo.run_Vmax,FlashInfo.flex_SD);

    ret = Init_Mutex();
    if (ret != 0) {
        LOG_ERROR("Init_Mutex() 失败, 错误码=%d", ret);
        return ret;
    }

     // 初始化CAN总线 (参数2表示初始化CAN0和CAN1)
     ret = Can_Init(2);
     if (ret != 0) {
         LOG_ERROR("Can_Init(2) 失败, 错误码=%d", ret);
         Destroy_Mutex();
         return ret;
     }
    
     //初始化IO
     ret = IO_Init();
     if (ret != 0) {
         LOG_ERROR("IO_Init() 失败, 错误码=%d", ret);
         // CAN已初始化成功,需要关闭CAN资源
         Can_Close();
         Destroy_Mutex();
         return ret;
     }
     //初始化扫码模块
     ret = Scan_Init();
     if (ret != 0) {
         LOG_ERROR("Scan_Init() 失败, 错误码=%d", ret);
         // 关闭已初始化的资源
         IO_Close();
         Can_Close();
         Destroy_Mutex();
         return ret;
     }


    // 当前测试车无 485 电池模块，暂停电池初始化（battery.{h,c} 保留，盛央现场车恢复）：
    //    ret = Battery_Init();
    //    if (ret != 0) {
    //        LOG_ERROR("Battery_Init() 失败, 错误码=%d", ret);
    //        // 关闭已初始化的资源
    //        IO_Close();
    //        Can_Close();
    //        Scan_Close();
    //        Destroy_Mutex();
    //        return ret;
    //    }
     


     //初始化获取避障数据
     ret = Init_Udp_Socket();
     if (ret != 0) {
         LOG_ERROR("Init_Udp_Socket() 失败, 错误码=%d", ret);
         // 关闭已初始化的资源
         IO_Close();
         Can_Close();
         Scan_Close();
         // Battery_Close(); // 测试车无 485 电池
         Destroy_Mutex();
         return ret;
     }
    // 初始化Web控制模块
    ret = Web_Control_Init();
    if (ret != 0) {
        LOG_ERROR("Web_Control_Init() 失败, 错误码=%d", ret);
        // 关闭已初始化的资源
        Close_Udp_Socket();
        IO_Close();
        Can_Close();
        Scan_Close();
        // Battery_Close(); // 测试车无 485 电池
        Destroy_Mutex();
        return ret;
    }
    
    // 当前纯本地模式暂不连接上位机 PES / WCS，后续兼容 PES 时恢复：
    //    if(FlashInfo.TCP_UDP_type == 2)
    //    {
    //
    //
    //        //初始化rcs-tcp_client
    //        ret = Tcp_Client_Init();
    //        if (ret != 0) {
    //            LOG_ERROR("Tcp_Client_Init() 失败, 错误码=%d", ret);
    //            // 关闭已初始化的资源
    //            Close_Udp_Socket();
    //            IO_Close();
    //            Can_Close();
    //            Scan_Close();
    //            Battery_Close();
    //            Web_Control_Stop();
    //            Destroy_Mutex();
    //            return ret;
    //        }
    //
    //    }else if (FlashInfo.TCP_UDP_type == 0)
    //    {
    //        //初始化wcs-tcp-sever
    //        ret = Tcp_Server_Init();
    //        if (ret != 0) {
    //            LOG_ERROR("Tcp_Server_Init() 失败, 错误码=%d", ret);
    //            // 关闭已初始化的资源
    //            Close_Udp_Socket();
    //            IO_Close();
    //            Can_Close();
    //            Scan_Close();
    //            Battery_Close();
    //            Web_Control_Stop();
    //            Destroy_Mutex();
    //            return ret;
    //        }
    //    }
    LOG_INFO("当前为纯本地任务模式，已跳过 PES/WCS TCP 网络初始化");

    // 加载本地表单独立配置（config/local_task.conf 不存在时静默回退默认值）。
    LocalTaskConfig_Load(NULL);

    if (!RssiStart())
        LOG_ERROR("信号采集未启动，车辆其他功能继续运行");

    if (!DistanceInitLocal(local_file))
        LOG_INFO("当前未绑定本地点位距离表 %s，本地表单将静默待命直至点位表就绪", local_file);

    if (Fleet_Reporter_Init() != 0) {
        LOG_WARN("本机多车状态上报初始化失败，车辆其他功能继续运行");
    }

    LOG_INFO("系统初始化成功");
    

    
    return 0;

}
/**
 * @brief 关闭各模块
 */
void Close_Model(void)
{
    Fleet_Reporter_Close();
    RssiClose();
    PositionDataClose();
    Can_Close();
	IO_Close();
    Close_Udp_Socket();
    // Battery_Close(); // 测试车无 485 电池，后续现场车恢复
    Scan_Close();
    Web_Control_Stop();
    camera_udp_close();
    // 当前纯本地模式未启动 PES/WCS 网络线程，后续兼容 PES 时恢复：
    //    Tcp_Client_Close();
    //    Tcp_Server_Stop();
    Destroy_Mutex();
    // ov_v/ov_v_1 由 scripts/stop_ros2.sh 统一停止，主程序只释放自身资源（与 shuttle-本地任务 保持一致）：
    //    system("bash /home/linux/linux_shuttle/shuttle/ov_v/run_dis_stop.sh");
    //    system("bash /home/linux/linux_shuttle/shuttle/ov_v_1/run_dis_stop.sh");
    //    system("bash /home/linux/linux_shuttle/shuttle/ov_v_2/run_dis_stop.sh");
    //    system("bash /home/linux/linux_shuttle/shuttle/ov_v_3/run_dis_stop.sh");
    DistanceClose();
}

/**
 * @brief 获取模块数据
 */
void Get_Model_Data(void)
{
    Get_IO_Data(&g_IO);
    Get_Can_Data(&g_can_data);
    Get_Distance_Data(&g_distance_data);
    Get_Web_Data(&g_web_data);
    Get_Scan_Data(&g_scan_data);
    // Get_Battery_Data(&g_battery_data); // 测试车无 485 电池，后续现场车恢复
}

static volatile int g_task_running = 1;

void Set_Task_Stop(void)
{
    g_task_running = 0;
}


void Task_Run(void)
{
    // static int client_close_flag = 0; // 纯本地模式暂不启停 PES 连接
    static cal_speed_time = 0;
    // static unsigned char camera_test_flag = 0; // 四相机开机自检在双相机测试车暂不启用
    RamData.componentType = 1;
    while(g_task_running)
    {
        LocalExecution_BeginControlCycle();
        // 获取模块数据
        Get_Model_Data();
        //计算速度
        // if(++cal_speed_time >=2)
        {
            cal_speed_time = 0;
            Calc_Speed();
        }
        
        //错误检查
        Check_Total_Error();

        //网页动作       
        process_web_control();  

        //电机动作
        Run_AllMotor();

        //安全检查
        Safty_Check();

        // 检查并处理 FlashInfo 参数修改
        Process_FlashInfo_Changes();

        // 同步本地运行态（故障 taskResult 与手动模式下扫码坐标同步）
        Sync_Local_Runtime_State();

        // 当前纯本地模式暂不组装 PES 上报帧，后续兼容 PES 时恢复：
        // Updata_To_Rcs_Data(&main_to_rcs_data);

        // 向本机 ROS 2 多车节点上报当前位置/轨迹/状态/电量（约 10Hz，非阻塞）
        Fleet_Reporter_Publish();


        //遍历地图
        //LOG_INFO("Map traversal status: %d\n", RamData.run_all_map);
        #if TRAV_MAP_ENABLE
        if(RamData.run_all_map)
        {
            // 纯本地模式未连接 PES，无需断开/重连 Tcp_Client：
            //            if(FlashInfo.TCP_UDP_type == 2 && client_close_flag==0)
            //            {
            //                Tcp_Client_Close();
            //            }
            //            client_close_flag = 1;
            process_travel_control();
        }
        // else if(RamData.run_all_map == 0)
        //        {
        //            if(client_close_flag == 1)
        //            {
        //                client_close_flag = 0;
        //                if(FlashInfo.TCP_UDP_type == 2)
        //                {
        //                    Tcp_Client_Init();
        //                }
        //            }
        //        }
        #endif
        // 当前双相机测试车无前/左相机，关闭四相机开机自检，后续切回四相机环境时恢复：
        //        if(camera_test_flag == 0)
        //        {
        //            camera_test();
        //            camera_test_flag = 1;
        //        }
        LocalExecution_EndControlCycle();

        //50ms
        usleep(50000);

	}


}




// int main()
// {
//     Init_Model();
//     Task_Run();
//     Close_Model();
// }
typedef struct 
{
    unsigned char record_target_point[3];
    unsigned char record_end_point[3];
    unsigned char task_flag;
}task_t;
task_t task;
void process_travel_control(void)
{   
    static unsigned char task_No= 0;

    // 1.解析小车状态
    if((RamData.err_total != 0) || (RamData.run_mode != 1 )  || (RamData.run_begin != 0) )
    {
        LOG_DEBUG("小车状态异常或在执行，不能下发任务,err=%d,run_mode=%d,run_begin=%d\n",RamData.err_total,RamData.run_mode,RamData.run_begin);
        if(RamData.err_total != 0)
        {
            task.task_flag = 0;
        }        
        return;
    }

    if(task.task_flag == 1)
    {
        //起点与当前任务一致则退出，不再次执行下发
        if(task.record_target_point[0] == RamData.TP_target_point[0] && task.record_target_point[1] == RamData.TP_target_point[1] && task.record_target_point[2] == RamData.TP_target_point[2])
        {
            LOG_DEBUG("起点与当前任务一致则退出\n");
            return;
        }
    }

    //2.根据当前点位查表寻找下一点位和方向
    int running_direction = 0;
    int next_x, next_y, next_z;
    search_next_point(RamData.TP_target_point[0],RamData.TP_target_point[1],RamData.TP_target_point[2], &next_x, &next_y, &next_z);
    if(next_x == RamData.TP_target_point[0] && next_y > RamData.TP_target_point[1] )
    {
        running_direction = 4; //左
    }else if(next_x == RamData.TP_target_point[0] && next_y < RamData.TP_target_point[1])
    {
        running_direction = 3; //右
    }else if(next_x < RamData.TP_target_point[0] && next_y == RamData.TP_target_point[1])
    {
        running_direction = 1; //后
    }else if(next_x > RamData.TP_target_point[0] && next_y == RamData.TP_target_point[1])
    {
        running_direction = 2; //前
    }
    LOG_INFO("遍历的当前点位:%d/%d/%d,下一点位:%d/%d/%d\n",RamData.TP_target_point[0],RamData.TP_target_point[1],RamData.TP_target_point[2],next_x,next_y,next_z);
    



    //3.计算下一点位到当前点的距离
    char pointA[12]={0};
    char pointB[12]={0};
    int running_distance = 0;
    sprintf(pointA,"%d/%d/%d",RamData.TP_target_point[0],RamData.TP_target_point[1],RamData.TP_target_point[2]);
    sprintf(pointB,"%d/%d/%d",next_x,next_y,next_z);    
    running_distance = GetDistanceFromLocal(pointA,pointB);
    LOG_INFO("遍历任务的方向和距离:%d,%d\n",running_direction,running_distance);
    if(running_distance <= 0)
    {
        return;
    }
    
    //4.填充任务
    HDRecMod hd_task_mod;
    unsigned short length = sizeof(HDRecMod);
    unsigned short task_length = 0;
    hd_task_mod.firstFrame = 0x20cd;
    RevCopyRam((unsigned char*)&length, (unsigned char*)&task_length, 2);
    hd_task_mod.length = task_length;
    hd_task_mod.seqNo = 0x00;
    hd_task_mod.deviveType = 1;
    hd_task_mod.deviceNo = FlashInfo.board_id;
    task_No++;
    if(task_No == 0) task_No = 1;
    hd_task_mod.taskNo = task_No;
    hd_task_mod.taskType = running_direction;
    unsigned int task_distance = 0;
    RevCopyRam((unsigned char*)&running_distance, (unsigned char*)&task_distance, 4);
    hd_task_mod.distance = task_distance;
    hd_task_mod.start_point[0] = RamData.TP_target_point[0];
    hd_task_mod.start_point[1] = RamData.TP_target_point[1];
    hd_task_mod.start_point[2] = RamData.TP_target_point[2];
    hd_task_mod.end_point[0] = next_x;
    hd_task_mod.end_point[1] = next_y;
    hd_task_mod.end_point[2] = next_z;
    hd_task_mod.hasrack = 0;
    if(next_x == 2 || next_x == 4 )
    {
        hd_task_mod.zhuanwanban = 1;
    }else
    {
        hd_task_mod.zhuanwanban = 0;
    }
    hd_task_mod.crc16 = 0;
    hd_task_mod.endFrame[0] = 0x02;
    hd_task_mod.endFrame[1] = 0xba;

    //5.任务下发（车端自主遍历轨迹）
    Rcs_shuttle_with_source((unsigned char *)&hd_task_mod, sizeof(HDRecMod), SHUTTLE_TASK_SOURCE_SELF);
    // LOG_DEBUG("遍历发送的消息是：\n");
    // for (int i = 0; i < sizeof(HDRecMod); i++) 
    // {
    //     LOG_INFO("%02x ", ((unsigned char*)&hd_task_mod)[i]);
    // }
    // LOG_INFO("\n");
    
    task.record_target_point[0] = RamData.TP_target_point[0];
    task.record_target_point[1] = RamData.TP_target_point[1];
    task.record_target_point[2] = RamData.TP_target_point[2];
    task.record_end_point[0] = next_x;
    task.record_end_point[1] = next_y;
    task.record_end_point[2] = next_z;
    task.task_flag = 1;
}


static void component_usage(void);
/**
 * @brief 纯本地模式核心运行态同步（抽出自原 Updata_To_Rcs_Data）
 *
 * 保留非 PES 依赖的两项底盘基础同步：
 * 1. 存在总故障时标记 taskResult = 0x03；
 * 2. 网页未激活/手动模式(web_mode == 0)时切回手动、取消 RSSI 采样，并将当前扫码点同步到 TP_target_point。
 */
static void Sync_Local_Runtime_State(void)
{
    int cancel_rssi = 0;

    pthread_mutex_lock(&RamData_mutex);
    // 1. 存在总故障时将当前任务结果标为 0x03（失败），方便本地任务线程及时感知
    if (RamData.err_total)
    {
        RamData.taskResult = 0x03;
    }
    // 2. 网页未激活或切回手动时，切回手动模式并用最新扫码坐标刷新车辆逻辑位置
    if (RamData.web_mode == 0)
    {
        cancel_rssi = 1;
        RamData.run_mode = 0;
        RamData.TP_target_point[0] = g_scan_data.x;
        RamData.TP_target_point[1] = g_scan_data.y;
        RamData.TP_target_point[2] = g_scan_data.z;
    }
    pthread_mutex_unlock(&RamData_mutex);

    // 3. 切回手动后在锁外取消未完成的信号采集，避免持锁调用外部模块
    if (cancel_rssi)
    {
        RssiCancelSample();
    }
}

//  当前纯本地模式暂不组装 PES 上报帧，原函数保留注释以便后续兼容 PES 时恢复：
// static void Updata_To_Rcs_Data(HDCMDACK *main_to_rcs_data)
// {
//     if (!main_to_rcs_data) {
//         LOG_ERROR("NULL pointer");
//         return;
//     }
//     if(RamData.err_total)
//     {
//         RamData.taskResult = 0x03;
//     }
//
//     pthread_mutex_lock(&main_to_rcs_data_mutex);
//     main_to_rcs_data->firstFrame = 0x20cd;          //数据头
//     main_to_rcs_data->length[0] = sizeof(HDCMDACK)>>8;	//长度
//     main_to_rcs_data->length[1] = sizeof(HDCMDACK);	//长度
//
//                                                     // 报文唯一标识
//     main_to_rcs_data->deviveType = 1;               //设备类型  1：穿梭板（华德）
//     main_to_rcs_data->deviceNo = FlashInfo.board_id;//设备编号
//     pthread_mutex_lock(&RamData_mutex);
//     if (RamData.task_source == SHUTTLE_TASK_SOURCE_PES)
//     {
//         RamData.pes_taskResult = RamData.taskResult;
//     }
//     main_to_rcs_data->taskNo = RamData.pes_taskNo;         //PES独立任务编号
//     main_to_rcs_data->taskResult = RamData.pes_taskResult; //PES独立任务结果
//     pthread_mutex_unlock(&RamData_mutex);
//     if(RamData.web_mode == 0)
//     {
//         RssiCancelSample();
//         RamData.run_mode = 0;
//         RamData.TP_target_point[0] = g_scan_data.x;
//         RamData.TP_target_point[1] = g_scan_data.y;
//         RamData.TP_target_point[2] = g_scan_data.z;
//     }
//     main_to_rcs_data->start_point[0] = RamData.TP_target_point[0];//起始点坐标
//     main_to_rcs_data->start_point[1] = RamData.TP_target_point[1];
//     main_to_rcs_data->start_point[2] = RamData.TP_target_point[2];
//     if((RamData.jack_dir == 2) || (RamData.jack_dir == 3) || (RamData.run_begin == order_run_front_check2) || (RamData.run_begin == order_run_front) || (RamData.run_begin == order_run_front_zero))//直行距离
//     {
//         main_to_rcs_data->distance[0] = (int)g_can_data.Zrun>>24;    //直行距离
//         main_to_rcs_data->distance[1] = (int)g_can_data.Zrun>>16;
//         main_to_rcs_data->distance[2] = (int)g_can_data.Zrun>>8;
//         main_to_rcs_data->distance[3] = (int)g_can_data.Zrun;
//     }else
//     {
//         main_to_rcs_data->distance[0] = (int)g_can_data.Hrun>>24;    //横行距离
//         main_to_rcs_data->distance[1] = (int)g_can_data.Hrun>>16;
//         main_to_rcs_data->distance[2] = (int)g_can_data.Hrun>>8;
//         main_to_rcs_data->distance[3] = (int)g_can_data.Hrun;
//     }
//
//     if(g_scan_data.scan_flag)
//     {
//         main_to_rcs_data->curBarcode[0] = g_scan_data.property; //扫码值
//         main_to_rcs_data->curBarcode[1] = g_scan_data.x;
//         main_to_rcs_data->curBarcode[2] = g_scan_data.y;
//         main_to_rcs_data->curBarcode[3] = g_scan_data.z;
//     }
//     if(RamData.run_mode == 0)
//     {
//         main_to_rcs_data->carState = 4;             //小车状态，1就绪；2任务中；3充电中；4管制；5异常
//     }else
//     {
//         if(RamData.run_begin == order_stop)
//         {
//             if (RamData.err_total)
//             {
//                 main_to_rcs_data->carState = 5;
//             }
//             // else if(show_data[42] == 1)
//             else if(0)
//             {
//                 main_to_rcs_data->carState = 3;
//             }else
//             {
//                 main_to_rcs_data->carState = 1;
//             }
//         }else
//         {
//             main_to_rcs_data->carState = 2;
//         }
//     }
//
//     if(RamData.jack_dir == 3){
//         main_to_rcs_data->palletState = 1;		                //举起状态
//     }else if((RamData.jack_dir == 1)||(RamData.jack_dir == 2)){
//         main_to_rcs_data->palletState = 0;
//     }
//     if(RamData.jack_dir == 1)
//     {
//         main_to_rcs_data->reserveState = 0x24;
//     }else if((RamData.jack_dir == 2)||(RamData.jack_dir == 3)) //巷道/货位
//     {
//         main_to_rcs_data->reserveState = 0x13;
//     }
//     main_to_rcs_data->moveDir = RamData.move_dir;               //移动方向
//     main_to_rcs_data->hasrack = g_IO.Front_thing|g_IO.Back_thing;	//是否带货
//     //电量: 485通讯正常时上报实际电量百分比(0-100)
//     main_to_rcs_data->electric = (unsigned char)(g_battery_data.percentage / 10);
//
//     main_to_rcs_data->error[0] = RamData.Err_state[0];                      //错误字
//     main_to_rcs_data->error[1] = RamData.Err_state[1];
//     main_to_rcs_data->error[2] = RamData.Err_state[2];
//     main_to_rcs_data->error[3] = RamData.Err_state[3];
//
//     main_to_rcs_data->endFrame = 0xba02;
//     pthread_mutex_unlock(&main_to_rcs_data_mutex);
//
// }

void Get_To_Rcs_Data(HDCMDACK *ack_rcs_send)
{
    if (!ack_rcs_send) {
        LOG_ERROR("NULL pointer");
        return;
    }
    
    if (pthread_mutex_lock(&main_to_rcs_data_mutex) != 0) {
        LOG_ERROR("Failed to lock mutex");
        return;
    }
    *ack_rcs_send = main_to_rcs_data;
//        printf("main_to_rcs_data.curBarcode[3]=%d\n",main_to_rcs_data.curBarcode[3]);
//        printf("ack_rcs_send.curBarcode[3]=%d\n",ack_rcs_send->curBarcode[3]);
    pthread_mutex_unlock(&main_to_rcs_data_mutex);
}


//电池低电量检测
void BatLowPowerCheck(void)
{
    static int BatLowTimeCount = 0;
    if( g_battery_data.voltage < 475 || g_battery_data.percentage < 250) 
	{
		if(++BatLowTimeCount > 1800) //50ms*1800=90000ms=90s
        { 
			BatLowTimeCount = 0;
			if(g_battery_data.current < 50)  Err_power_low = 1; //电压低报警,不在充电时才报警
		}
	}else{ //清除运动时电压低于46.6V的计数
		BatLowTimeCount = 0;
	}
    if(g_battery_data.percentage < 300)
    {
       RamData.CapLow = 1;
    }else
    {
        RamData.CapLow = 0;
    }
}


static void Check_Total_Error(void)
{
    int i = 0;
    unsigned char err = 0;

    //检查总错误状态
    pthread_mutex_lock(&RamData_mutex);
    // 测试车无 485 电池模块，关闭低电量与电池通讯超时检测（后续现场车恢复）：
    //    BatLowPowerCheck(); //低电压检查
    //    if(g_battery_data.commu_timeout == 1) //电池通讯超时检测
    //    {
    //        Err_bat_comm_timeout = 1;
    //    }
    if(g_IO.commu_timeout == 1) //IO通讯超时检测
    {
        Err_IO_comm_timeout = 1;
    }
    if(g_can_data.Zrunalarm>0) //直行驱动器错误检测
    {
        Err_driveZ = 1;
    }
    if(g_can_data.Jackalarm>0) //顶升驱动器错误检测
    {
        Err_driveJ = 1;
    }
    //驱动器通讯中断
    if(g_can_data.Zruncomm)
    {
        Err_commZ = 1;
    }
    if(g_can_data.Jackcomm)
    {
        Err_commJ = 1;
    }
    //扫码错误检测
    if(g_scan_data.commu_timeout == 1)
    {
        Err_scan_comm_timeout = 1;       
    }


    for(i=0;i<6;i++)
    {
        if(RamData.Err_state[i] != 0)
        {
            err = 1;           
            break;
        }
    }
    RamData.err_total = err;
    pthread_mutex_unlock(&RamData_mutex); 
    return;
     
}




//  四相机开机自检函数（当前双相机测试车环境暂不启用，后续切回四相机环境时恢复）：
// void camera_test(void)
// {
//     static int test_count = 0;
//     static int test_flag = 0;
//     static int front_camera_error = 0;
//     static int back_camera_error = 0;
//     static int left_camera_error = 0;
//     static int right_camera_error = 0;
//     if(test_flag == 0)
//     {
//         //相机测试
//         //前
//         avoid_obstacle.dir = TF_front;
//         ++test_count;
//         if(test_count < 80) //4s
//         {
//             return;
//         }
//         if(test_count == 81)
//         {
//             Pause_Udp_Request();
//             sleep(0.1);
//             Switch_To_Zone1(UDP_PORT_FRONT);
//             sleep(0.1);
//             Resume_Udp_Request();
//         }
//         if(++test_count < 160) //4s
//         {
//             return;
//         }
//         if(Err_radar_comm_timeout == 1)
//         {
//             LOG_ERROR("前避障相机索引1通信超时,重启前相机服务");
//             front_camera_error = 1;
//             // system("nohup bash /home/linux/linux_shuttle/ov_v/run_dis_start.sh > /dev/null 2>&1 &");
//         }
//         Err_radar_comm_timeout = 0;
//         //前
//         if(test_count == 161)
//         {
//             avoid_obstacle.dir = TF_front;
//             Pause_Udp_Request();
//             sleep(0.1);
//             Switch_To_Zone2(UDP_PORT_FRONT);
//             sleep(0.1);
//             Resume_Udp_Request();
//         }
//         if(++test_count < 240) //4s
//         {
//             return;
//         }
//         if(Err_radar_comm_timeout == 1)
//         {
//             LOG_ERROR("前避障相机索引2通信超时,重启前相机服务");
//             front_camera_error = 1;
//
//             // system("nohup bash /home/linux/linux_shuttle/ov_v/run_dis_start.sh > /dev/null 2>&1 &");
//         }
//         Err_radar_comm_timeout = 0;
//
//         //后
//         if(test_count == 241)
//         {
//             Pause_Udp_Request();
//             sleep(0.1);
//             Switch_To_Zone1(UDP_PORT_BACK);
//             sleep(0.1);
//             Resume_Udp_Request();
//             avoid_obstacle.dir = TF_back;
//         }
//         if (++test_count < 320) //4s
//         {
//             return;
//         }
//         if(Err_radar_comm_timeout == 1)
//         {
//             LOG_ERROR("后避障相机索引1通信超时,重启后相机服务");
//             back_camera_error = 1;
//             // system("nohup bash /home/linux/linux_shuttle/ov_v_1/run_dis_start.sh > /dev/null 2>&1 &");
//         }
//         Err_radar_comm_timeout = 0;
//
//         if (test_count == 321)
//         {
//             Pause_Udp_Request();
//             sleep(0.1);
//             Switch_To_Zone2(UDP_PORT_BACK);
//             sleep(0.1);
//             Resume_Udp_Request();
//         }
//         if(++test_count < 400) //4s
//         {
//             return;
//         }
//         if(Err_radar_comm_timeout == 1)
//         {
//             LOG_ERROR("后避障相机索引2通信超时,重启后相机服务");
//             back_camera_error = 1;
//             // system("nohup bash /home/linux/linux_shuttle/ov_v_1/run_dis_start.sh > /dev/null 2>&1 &");
//         }
//         Err_radar_comm_timeout = 0;
//         //左
//         if(test_count == 401)
//         {
//             avoid_obstacle.dir = TF_left_F;
//         }
//         if(++test_count < 480) //4s
//         {
//             return;
//         }
//         if(Err_radar_comm_timeout == 1)
//         {
//             LOG_ERROR("左避障相机通信超时,重启左相机服务");
//             left_camera_error = 1;
//             // system("nohup bash /home/linux/linux_shuttle/ov_v_2/run_dis_start.sh > /dev/null 2>&1 &");
//         }
//         Err_radar_comm_timeout = 0;
//         //右
//         if(test_count == 481)
//         {
//             avoid_obstacle.dir = TF_right_F;
//         }
//         if(++test_count < 560) //4s
//         {
//             return;
//         }
//         if(Err_radar_comm_timeout == 1)
//         {
//             LOG_ERROR("右避障相机通信超时,重启右相机服务");
//             right_camera_error = 1;
//             // system("nohup bash /home/linux/linux_shuttle/ov_v_2/run_dis_start.sh > /dev/null 2>&1 &");
//         }
//
//         if(RamData.front_camera_error)
//         {
//             avoid_obstacle.dir = TF_front;
//         }else if(RamData.back_camera_error)
//         {
//             avoid_obstacle.dir = TF_back;
//         }else if(RamData.left_camera_error)
//         {
//             avoid_obstacle.dir = TF_left_F;
//         }else if(RamData.right_camera_error)
//         {
//             avoid_obstacle.dir = TF_right_F;
//         }
//          if(test_count > 561 && RamData.front_camera_error == 0 && RamData.back_camera_error == 0 &&\
//                                 RamData.left_camera_error == 0 && RamData.right_camera_error == 0)
//         {
//             test_flag = 1;
//         }
//
//     }
//
//
//
//
// //    system("nohup bash /home/linux/linux_shuttle/ov_v_1/run_dis_start.sh > /dev/null 2>&1 &");
//
// }






