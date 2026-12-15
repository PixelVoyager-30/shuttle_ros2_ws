


#include "can_motor.h"
#include "math.h"
#include "can_drive.h"
#include "../../common/typestr.h"
#include <unistd.h>
 

can_send_t CANsend;

unsigned char LS_set_mode(unsigned short id)
{
    CANsend.buf[0]=0x2f;   
    CANsend.buf[1]=0x60;
    CANsend.buf[2]=0x60;
    CANsend.buf[3]=0x00;
    CANsend.buf[4]=0x11;//切换为专用位置模式
    CANsend.buf[5]=0x00;
    CANsend.buf[6]=0x00;
    CANsend.buf[7]=0x00;
	if(Can0_Send_Msg(id,CANsend.buf,8))
	{
		if(Can0_Send_Msg(id,CANsend.buf,8)) return 1;
	}
	usleep(2000);
}


//id 0:所有驱动器
unsigned char LS_can_wakeup(unsigned short id)
{
	CANsend.buf[0]=0x81;   
	CANsend.buf[1]=0x00;
	CANsend.buf[2]=0x00;
	CANsend.buf[3]=0x00;
	CANsend.buf[4]=0x00;
	CANsend.buf[5]=0x00; 
	CANsend.buf[6]=0x00;
	CANsend.buf[7]=0x00;
	if(Can0_Send_Msg(id,CANsend.buf,8))
	{
		if(Can0_Send_Msg(id,CANsend.buf,8)) return 1;
	}
	usleep(2000);
	CANsend.buf[0]=0x01;
	CANsend.buf[2]=0x00;
	CANsend.buf[3]=0x00;
	CANsend.buf[4]=0x00;
	CANsend.buf[5]=0x00; 
	CANsend.buf[6]=0x00;
	CANsend.buf[7]=0x00;
	if(Can0_Send_Msg(id,CANsend.buf,8))
	{
		if(Can0_Send_Msg(id,CANsend.buf,8)) return 1;
	}
	usleep(2000);
	return 0;
}

unsigned char LS_set_add_speed(unsigned int a_speed,unsigned short id)//设置加速度
{
	CANsend.buf[0]=0x23;   //设置加速度
	CANsend.buf[1]=0x83;
	CANsend.buf[2]=0x60;
	CANsend.buf[3]=0x00;
	CANsend.buf[4]=a_speed;//右8
	CANsend.buf[5]=a_speed>>8; //左8
	CANsend.buf[6]=a_speed>>16;
	CANsend.buf[7]=a_speed>>24;
	if(Can0_Send_Msg(id,CANsend.buf,8))
	{
		if(Can0_Send_Msg(id,CANsend.buf,8)) return 1;
	}
	usleep(2000);
	return 0;
}

unsigned char LS_set_cut_speed(unsigned int c_speed,unsigned short id)//设置减速度
{
	CANsend.buf[0]=0x23;   //设置减速度
	CANsend.buf[1]=0x84;
	CANsend.buf[2]=0x60;
	CANsend.buf[3]=0x00;
	CANsend.buf[4]=c_speed;//右8
	CANsend.buf[5]=c_speed>>8; //左8
	CANsend.buf[6]=c_speed>>16;
	CANsend.buf[7]=c_speed>>24;
	if(Can0_Send_Msg(id,CANsend.buf,8))
	{
		if(Can0_Send_Msg(id,CANsend.buf,8)) return 1;
	}
	usleep(2000);
	return 0;
}

unsigned char LS_jog(int speed,unsigned short id) //点动低速运动指令发送一遍 正/反  速度  设备地址
{  
//	if(CANsend.flag==0)
//	{
		CANsend.buf[0]=0x2f;   //切换速度模式
		CANsend.buf[1]=0x60;
		CANsend.buf[2]=0x60;
		CANsend.buf[3]=0x00;
		CANsend.buf[4]=0x03;
		CANsend.buf[5]=0x00;
		CANsend.buf[6]=0x00;
		CANsend.buf[7]=0x00;
		if(Can0_Send_Msg(id,CANsend.buf,8))
		{
			if(Can0_Send_Msg(id,CANsend.buf,8)) return 1;
		}
      	usleep(2000);

        CANsend.buf[0]=0x2B;   //使能
		CANsend.buf[1]=0x40;
		CANsend.buf[2]=0x60;
		CANsend.buf[3]=0x00;
		CANsend.buf[4]=0x0f;
		CANsend.buf[5]=0x00; 
		CANsend.buf[6]=0x00;
		CANsend.buf[7]=0x00;
		if(Can0_Send_Msg(id,CANsend.buf,8))
		{
			if(Can0_Send_Msg(id,CANsend.buf,8)) return 1;
		}
		usleep(2000);
        
		if((id == JackID)||(id == Jack2ID))
		{
			LS_set_add_speed(1000000,id);//设置加速度

			LS_set_cut_speed(1000000,id);//设置减速度
		}else{
			LS_set_add_speed(100000,id);//设置加速度
			LS_set_cut_speed(100000,id);//设置减速度
		}

		CANsend.buf[0]=0x23;   //设置速度--正值整转，负值反转
		CANsend.buf[1]=0xff;
		CANsend.buf[2]=0x60;
		CANsend.buf[3]=0x00;
		CANsend.buf[4]=speed;//右8
		CANsend.buf[5]=speed>>8; //左8
		CANsend.buf[6]=speed>>16;
		CANsend.buf[7]=speed>>24;
		if(Can0_Send_Msg(id,CANsend.buf,8))
		{
			if(Can0_Send_Msg(id,CANsend.buf,8)) return 1;
		}
        usleep(2000);
//		 CANsend.flag=1; 			
//	}
	return 0; 
		
}	


//急停减速度
//deceleration = 200000;
unsigned char LS_stop_Dece( unsigned int deceleration,unsigned short id)
{	
	CANsend.buf[0]=0x23;   
	CANsend.buf[1]=0x85;
	CANsend.buf[2]=0x60;
	CANsend.buf[3]=0x00;
	CANsend.buf[4]=deceleration;
	CANsend.buf[5]=deceleration>>8; 
	CANsend.buf[6]=deceleration>>16; 
	CANsend.buf[7]=deceleration>>24;
	if(Can0_Send_Msg(id,CANsend.buf,8))
	{
		if(Can0_Send_Msg(id,CANsend.buf,8)) return 1;
	}
	usleep(2000);
	return 0;	
}

//停止 ---急停
//2-带使能停止  0-不带使能停止
unsigned char LS_stop(unsigned char n,unsigned short id)
{
	CANsend.buf[0]=0x23;   //速度模式下的设置速度0
	CANsend.buf[1]=0xff;
	CANsend.buf[2]=0x60;
	CANsend.buf[3]=0x00;
	CANsend.buf[4]=0;//右8
	CANsend.buf[5]=0; //左8
	CANsend.buf[6]=0;
	CANsend.buf[7]=0;
	if(Can0_Send_Msg(id,CANsend.buf,8))
	{
		if(Can0_Send_Msg(id,CANsend.buf,8)) return 1;
	}	
	usleep(2000);

	CANsend.buf[0]=0x23;   //位置模式下的设置速度0
	CANsend.buf[1]=0x81;
	CANsend.buf[2]=0x60;
	CANsend.buf[3]=0x00;
	CANsend.buf[4]=0;//右8
	CANsend.buf[5]=0; //左8
	CANsend.buf[6]=0;
	CANsend.buf[7]=0;
	if(Can0_Send_Msg(id,CANsend.buf,8))
	{
		if(Can0_Send_Msg(id,CANsend.buf,8)) return 1;
	}	
	usleep(2000);         
    
    
    CANsend.buf[0]=0x2B;   
    CANsend.buf[1]=0x40;
    CANsend.buf[2]=0x60;
    CANsend.buf[3]=0x00;
    CANsend.buf[4]=n;
    CANsend.buf[5]=0x00; 
    CANsend.buf[6]=0x00;
    CANsend.buf[7]=0x00;
    if(Can0_Send_Msg(id,CANsend.buf,8))
    {
        if(Can0_Send_Msg(id,CANsend.buf,8)) return 1;
    }
    usleep(2000);
    
  	return 0;
}


unsigned char LS_ClearCount(unsigned short id) //反馈位置清零
{
    CANsend.buf[0]=0x23;   //速度模式下的设置速度0
    CANsend.buf[1]=0xff;
    CANsend.buf[2]=0x60;
    CANsend.buf[3]=0x00;
    CANsend.buf[4]=0;//右8
    CANsend.buf[5]=0; //左8
    CANsend.buf[6]=0;
    CANsend.buf[7]=0;
    if(Can0_Send_Msg(id,CANsend.buf,8))
    {
        if(Can0_Send_Msg(id,CANsend.buf,8)) return 1;
    }	
    usleep(2000);

    CANsend.buf[0]=0x23;   //位置模式下的设置速度0
    CANsend.buf[1]=0x81;
    CANsend.buf[2]=0x60;
    CANsend.buf[3]=0x00;
    CANsend.buf[4]=0;//右8
    CANsend.buf[5]=0; //左8
    CANsend.buf[6]=0;
    CANsend.buf[7]=0;
    if(Can0_Send_Msg(id,CANsend.buf,8))
    {
        if(Can0_Send_Msg(id,CANsend.buf,8)) return 1;
    }	
    usleep(2000);              
    
    //行走驱动器新固件清零（测试车使用雷赛；盛央现场车使用儒竞时切换下方注释）
    CANsend.buf[0]=0x23;   
    CANsend.buf[1]=0x10;
    CANsend.buf[2]=0x26; //雷赛
    // CANsend.buf[0]=0x2B;   
    // CANsend.buf[1]=0x10;	
    // CANsend.buf[2]=0x25; 	//儒竞
    CANsend.buf[3]=0x00;
    CANsend.buf[4]=0x01;
    CANsend.buf[5]=0x00; 
    CANsend.buf[6]=0x00;
    CANsend.buf[7]=0x00;
    if(Can0_Send_Msg(id,CANsend.buf,8))
    {
        if(Can0_Send_Msg(id,CANsend.buf,8)) return 1;
    }
    usleep(2000);      
    
    CANsend.buf[0]=0x2f;   
    CANsend.buf[1]=0x60;
    CANsend.buf[2]=0x60;
    CANsend.buf[3]=0x00;
    CANsend.buf[4]=0x01;//切换为位置模式
    CANsend.buf[5]=0x00;
    CANsend.buf[6]=0x00;
    CANsend.buf[7]=0x00;
    if(Can0_Send_Msg(id,CANsend.buf,8))
    {
        if(Can0_Send_Msg(id,CANsend.buf,8)) return 1;
    }
    usleep(2000);        
        
        CANsend.buf[0]=0x2B;   //停止
        CANsend.buf[1]=0x40;
        CANsend.buf[2]=0x60;
        CANsend.buf[3]=0x00;
        CANsend.buf[4]=2;
        CANsend.buf[5]=0x00; 
        CANsend.buf[6]=0x00;
        CANsend.buf[7]=0x00;
        if(Can0_Send_Msg(id,CANsend.buf,8))
        {
            if(Can0_Send_Msg(id,CANsend.buf,8)) return 1;
        }
        usleep(2000);
        
//		//原清零
//		CANsend.buf[0]=0x2f;   //设置运行模式为原点模式
//		CANsend.buf[1]=0x60;
//		CANsend.buf[2]=0x60;
//		CANsend.buf[3]=0x00;
//		CANsend.buf[4]=0x06;
//		CANsend.buf[5]=0x00; 
//		CANsend.buf[6]=0x00;
//		CANsend.buf[7]=0x00;
//		if(Can0_Send_Msg(id,CANsend.buf,8))
//		{
//			if(Can0_Send_Msg(id,CANsend.buf,8)) return 1;
//		}
//		usleep(2000);
//		CANsend.buf[0]=0x2f;   //设置回零方式：把当前位置设为零点
//		CANsend.buf[1]=0x98;
//		CANsend.buf[2]=0x60;
//		CANsend.buf[3]=0x00;
//		CANsend.buf[4]=0x23;
//		CANsend.buf[5]=0x00; 
//		CANsend.buf[6]=0x00;
//		CANsend.buf[7]=0x00;
//		if(Can0_Send_Msg(id,CANsend.buf,8))
//		{
//			if(Can0_Send_Msg(id,CANsend.buf,8)) return 1;
//		}
//		usleep(2000);
//		CANsend.buf[0]=0x2B;   //准备启动当前位置为原点
//		CANsend.buf[1]=0x40;
//		CANsend.buf[2]=0x60;
//		CANsend.buf[3]=0x00;
//		CANsend.buf[4]=0x0f;
//		CANsend.buf[5]=0x00; 
//		CANsend.buf[6]=0x00;
//		CANsend.buf[7]=0x00;
//		if(Can0_Send_Msg(id,CANsend.buf,8))
//		{
//			if(Can0_Send_Msg(id,CANsend.buf,8)) return 1;
//		}
//		usleep(2000);
//		CANsend.buf[0]=0x2b;   //设置当前位置为原点
//		CANsend.buf[1]=0x40;
//		CANsend.buf[2]=0x60;
//		CANsend.buf[3]=0x00;
//		CANsend.buf[4]=0x1f;
//		CANsend.buf[5]=0x00; 
//		CANsend.buf[6]=0x00;
//		CANsend.buf[7]=0x00;
//		if(Can0_Send_Msg(id,CANsend.buf,8))
//		{
//			if(Can0_Send_Msg(id,CANsend.buf,8)) return 1;
//		}
//		usleep(2000);

  return 0;	
	
}

unsigned char LS_Enable(unsigned short value,unsigned short id) //使能 写0xf使能，写0x00断使能
{
	CANsend.buf[0]=0x2B;   
	CANsend.buf[1]=0x40;
	CANsend.buf[2]=0x60;
	CANsend.buf[3]=0x00;
	if(value == 1)
	{
		CANsend.buf[4]=0x0f;//右8
	}else if(value == 0)
	{
		CANsend.buf[4]=0x00;//右8
	}
	CANsend.buf[5]=0x00; //左8
	CANsend.buf[6]=0x00;
	CANsend.buf[7]=0x00;
	if(Can0_Send_Msg(id,CANsend.buf,8))
	{
		if(Can0_Send_Msg(id,CANsend.buf,8)) return 1;
	}
	return 0;
}


//位置模式
unsigned char LS_ModeOne(float acc,float dec,float speed,float add1,unsigned short id)
{
	unsigned int speed_add,speed_cut;
	unsigned int speed1;
    char run_begin = 0;

    
    run_begin = RamData.run_begin;

	//传入速度参数检查
	float runAcc = acc;
	float runDec = dec;
	float runMaxV = speed;
	if(runAcc > 1) runAcc = 0.3f;
	if(runDec > 1) runDec = 0.3f;
	if(RamData.jack_dir == 1) //横行最大速度1.6
	{
		if(runMaxV > 2) runMaxV = 1.6f;
	}else					  //直行最大速度1.3
	{
		if(runMaxV > 2) runMaxV = 1.3f;
	}

	//位置信息转换
	if(id==ZrunID && (run_begin == order_run_front)) 
	{
		Location.s=(int)(add1/CAN_run_KZ*RUJing_pulse);
	}
	else if(id==HrunID)
	{
		Location.s=(int)(add1/CAN_run_KH*RUJing_pulse);
	}
	else if((id==JackID) || (id==Jack2ID))
	{
		Location.s=(int)add1;
	}

	//速度信息转换
	if((id==ZrunID) && (run_begin == order_run_front))
	{
		speed_add = 12.3*RUJing_pulse*runAcc/(0.106*3.1415926);//减速比*一圈(10000个脉冲)*加速度/轮子周长
		speed_cut = 12.3*RUJing_pulse*runDec/(0.106*3.1415926);
		speed1=12.3*RUJing_pulse*runMaxV/(0.106*3.1415926);	
		//FlashInfo.runH_Vmax = speed1/12.3*(0.106*3.1415926)=3000/12.3*(0.106*3.1415926)=81.22/60
	}else if(id==HrunID) //横行
	{	
		speed_add = 10.6*RUJing_pulse*runAcc/(0.110*3.1415926);//减速比*一圈(10000个脉冲)*加速度/轮子周长
		speed_cut = 10.6*RUJing_pulse*runDec/(0.110*3.1415926);
		speed1=10.6*RUJing_pulse*runMaxV/(0.113*3.1415926);	
		//FlashInfo.runH_Vmax = speed1/10.6*(0.113*3.1415926)=3000/10.6*(0.113*3.1415926)=100.47/60
		//4000/10.6*(0.113*3.1415926)=2.23
		//3500/10.6*(0.113*3.1415926)=1.95
	}else if(id==JackID)
	{
		speed_add = 80*10000;//100wan
		speed_cut = 80*10000;//100wan
		speed1=40*10000;//30*60=1800转/分钟		
	}else
	{
		printf("Error: Invalid ID in LS_ModeOne\n");
		return 1;
	}
	
	//报文组合
	if(CANsend.flag==0)
	{
		CANsend.buf[0]=0x2f;   
		CANsend.buf[1]=0x60;
		CANsend.buf[2]=0x60;
		CANsend.buf[3]=0x00;
		CANsend.buf[4]=0x01;//切换为位置模式， 0x11 模式切换为行走轴专用运动模式
		CANsend.buf[5]=0x00;
		CANsend.buf[6]=0x00;
		CANsend.buf[7]=0x00;
		if(Can0_Send_Msg(id,CANsend.buf,8))
		{
			if(Can0_Send_Msg(id,CANsend.buf,8)) return 1;
		}
		usleep(2000);
		
		CANsend.buf[0]=0x23;   //设置加速度
		CANsend.buf[1]=0x83;
		CANsend.buf[2]=0x60;
		CANsend.buf[3]=0x00;
		CANsend.buf[4]=speed_add;//右8
		CANsend.buf[5]=speed_add>>8; //左8
		CANsend.buf[6]=speed_add>>16;
		CANsend.buf[7]=speed_add>>24;
		if(Can0_Send_Msg(id,CANsend.buf,8))
		{
			if(Can0_Send_Msg(id,CANsend.buf,8)) return 1;
		}
		usleep(2000);
		
		CANsend.buf[0]=0x23;   //设置减速度
		CANsend.buf[1]=0x84;
		CANsend.buf[2]=0x60;
		CANsend.buf[3]=0x00;
		CANsend.buf[4]=speed_cut;//右8
		CANsend.buf[5]=speed_cut>>8; //左8
		CANsend.buf[6]=speed_cut>>16;
		CANsend.buf[7]=speed_cut>>24;
		if(Can0_Send_Msg(id,CANsend.buf,8))
		{
			if(Can0_Send_Msg(id,CANsend.buf,8)) return 1;
		}
		usleep(2000);
		
		CANsend.buf[0]=0x23;   //设置s1段运行速度
		CANsend.buf[1]=0x81;
		CANsend.buf[2]=0x60;
		CANsend.buf[3]=0x00;
		CANsend.buf[4]=speed1;//右8
		CANsend.buf[5]=speed1>>8; //左8
		CANsend.buf[6]=speed1>>16;
		CANsend.buf[7]=speed1>>24; 
		if(Can0_Send_Msg(id,CANsend.buf,8))
		{
			if(Can0_Send_Msg(id,CANsend.buf,8)) return 1;
		}
		usleep(2000);
		
		CANsend.buf[0]=0x23;   //设置s1段运行距离
		CANsend.buf[1]=0x7a;
		CANsend.buf[2]=0x60;
		CANsend.buf[3]=0x00;
		CANsend.buf[4]=Location.buf[0];
		CANsend.buf[5]=Location.buf[1];
		CANsend.buf[6]=Location.buf[2];
		CANsend.buf[7]=Location.buf[3];
		if(Can0_Send_Msg(id,CANsend.buf,8))
		{
			if(Can0_Send_Msg(id,CANsend.buf,8)) return 1;
		}
		usleep(2000);
			
		if(id == ZrunID)
		{
			// 变址变速运动  2f-3f   绝对运动0f-1f  相对运动4f-5f
			CANsend.buf[0]=0x2b;   //更新运动参数
			CANsend.buf[1]=0x40;
			CANsend.buf[2]=0x60;
			CANsend.buf[3]=0x00;
			CANsend.buf[4]=0x2f;//右8      
			CANsend.buf[5]=0x00; //左8
			CANsend.buf[6]=0x00;
			CANsend.buf[7]=0x00; 
			if(Can0_Send_Msg(id,CANsend.buf,8))
			{
				if(Can0_Send_Msg(id,CANsend.buf,8)) return 1;
			}
			usleep(2000);
			
			CANsend.buf[0]=0x2b;   //触发运动
			CANsend.buf[1]=0x40;
			CANsend.buf[2]=0x60;
			CANsend.buf[3]=0x00;
			CANsend.buf[4]=0x3f;
			CANsend.buf[5]=0x00;
			CANsend.buf[6]=0x00;
			CANsend.buf[7]=0x00;
			if(Can0_Send_Msg(id,CANsend.buf,8))
			{
				if(Can0_Send_Msg(id,CANsend.buf,8)) return 1;
			}
			usleep(2000);			
		}else if(id == JackID)
		{
			CANsend.buf[0]=0x2b;   //更新运动参数
			CANsend.buf[1]=0x40;
			CANsend.buf[2]=0x60;
			CANsend.buf[3]=0x00;
			CANsend.buf[4]=0x0f;//右8      
			CANsend.buf[5]=0x00; //左8
			CANsend.buf[6]=0x00;
			CANsend.buf[7]=0x00; 
			if(Can0_Send_Msg(id,CANsend.buf,8))
			{
				if(Can0_Send_Msg(id,CANsend.buf,8)) return 1;
			}
			usleep(2000);
			
			CANsend.buf[0]=0x2b;   //触发运动
			CANsend.buf[1]=0x40;
			CANsend.buf[2]=0x60;
			CANsend.buf[3]=0x00;
			CANsend.buf[4]=0x1f;
			CANsend.buf[5]=0x00;
			CANsend.buf[6]=0x00;
			CANsend.buf[7]=0x00;
			if(Can0_Send_Msg(id,CANsend.buf,8))
			{
				if(Can0_Send_Msg(id,CANsend.buf,8)) return 1;
			}
			usleep(2000);	

		}
		if(id == ZrunID)
		{
			if((fabs(g_can_data.Zrun) > 10)||(fabs(g_can_data.Hrun)>10)) 
			{           
				CANsend.flag=1; 
				RamData.can_sent_tm = 0;
			}else
			{
				if(++RamData.can_sent_tm>200)
				{               
					Err_commZ = 1;
				}
			}
		}else
		{
            if(RamData.P_count == 3 || RamData.P_count == 5) //从横行切,起点为横行
            {
                if(fabs(g_can_data.Jack) > 10000) 
				{
					RamData.can_sent_tm = 0;
					CANsend.flag=1; 
				}else 
				{
					if(++RamData.can_sent_tm>200)
					{               
						Err_commJ = 1;
					}
				}
                
            }else if(RamData.P_count == 6 )                 //从直行切
            {
                if(fabs(g_can_data.Jack-(unsigned int)(FlashInfo.flex_SD*10000)) > 10000) 
				{
					RamData.can_sent_tm = 0;
					CANsend.flag=1; 
				}else 
				{
					if(++RamData.can_sent_tm>200)
					{               
						Err_commJ = 1;
					}
				}
                
            }else if(RamData.P_count == 4 )                 //从举起切
            {
                if(fabs(g_can_data.Jack-(unsigned int)(FlashInfo.flex_SD_put*10000)) > 10000)
				{		
					RamData.can_sent_tm = 0;
					CANsend.flag=1;
				}else
				{
					if(++RamData.can_sent_tm>200)
					{               
						Err_commJ = 1;
					}
				}
            }
			  
		}
	}
	return 0;
}


//行走轴专用运动模式
unsigned char LS_ModeTwo(float acc,float dec,float speed,float add1,unsigned short id)
{
	unsigned int speed_add,speed_cut;
	unsigned int speed1,speed2;
    
	//传入速度参数检查
	float runAcc = acc;
	float runDec = dec;
	float runMaxV = speed;
	if(runAcc > 1) runAcc = 0.3f;
	if(runDec > 1) runDec = 0.3f;

    //限制
    if(RamData.encode_adjust_flag== 1 || RamData.encode_adjust_flagH == 1)
    {
        runAcc = 0.3f;
        runDec = 0.3f;
        if(runMaxV > 0.6f) runMaxV = 0.5f;
    }

	//位置信息转换
	if(id==ZrunID && (RamData.run_begin == order_run_front))
	{
		Location.s=(int)(add1/CAN_run_KZ*10000.0f);
	}
	else if(id==HrunID)
	{
		Location.s=(int)(add1/CAN_run_KH*10000.0f);
	}

	//速度信息转换
	if((id==ZrunID) && (RamData.run_begin == order_run_front))
	{
		if(runMaxV > 1.5f) runMaxV = 1.3f; 					//直行最大速度1.3
		speed_add = 12.3f*10000*runAcc/(0.106f*3.141592f);	//减速比*一圈(10000个脉冲)*加速度/轮子周长
		speed_cut = 12.3f*10000*runDec/(0.106f*3.141592f);
		speed1=12.3f*10000*runMaxV/(0.106f*3.141592f);
		speed2=FlashInfo.runZ_mix_adc*12.3f*10000*1/(0.106f*3.141592f); //直行定位速度
		
		//FlashInfo.runH_Vmax = speed1/12.3*(0.106*3.1415926)=3000/12.3*(0.106*3.1415926)=81.22/60
	}else if(id==HrunID) //横行
	{	
		if(runMaxV > 1.7f) runMaxV = 1.6f; 					//横行最大速度1.6
		speed_add = 10.6f*10000*runAcc/(0.110f*3.141592f);	//减速比*一圈(10000个脉冲)*加速度/轮子周长
		speed_cut = 10.6f*10000*runDec/(0.110f*3.141592f);
		speed1= 10.6f*10000*runMaxV/(0.113f*3.141592f);	
		speed2= FlashInfo.runH_mix_adc*10.6f*10000*1/(0.113f*3.141592f);		//横行定位速度
		
		//FlashInfo.runH_Vmax = speed1/10.6*(0.113*3.1415926)=3000/10.6*(0.113*3.1415926)=100.47/60
		//4000/10.6*(0.113*3.1415926)=2.23
		//3500/10.6*(0.113*3.1415926)=1.95
	}	
    
	//报文组合
	if(CANsend.flag==0)
	{
		CANsend.buf[0]=0x2f;   
		CANsend.buf[1]=0x60;
		CANsend.buf[2]=0x60;
		CANsend.buf[3]=0x00;
		CANsend.buf[4]=0x11;//0x11 模式切换为行走轴专用运动模式
		CANsend.buf[5]=0x00;
		CANsend.buf[6]=0x00;
		CANsend.buf[7]=0x00;
		if(Can0_Send_Msg(id,CANsend.buf,8))
		{
			if(Can0_Send_Msg(id,CANsend.buf,8)) return 1;
		}
		usleep(2000);
		
		CANsend.buf[0]=0x23;   //设置加速度
		CANsend.buf[1]=0x83;
		CANsend.buf[2]=0x60;
		CANsend.buf[3]=0x00;
		CANsend.buf[4]=speed_add;//右8
		CANsend.buf[5]=speed_add>>8; //左8
		CANsend.buf[6]=speed_add>>16;
		CANsend.buf[7]=speed_add>>24;
		if(Can0_Send_Msg(id,CANsend.buf,8))
		{
			if(Can0_Send_Msg(id,CANsend.buf,8)) return 1;
		}
		usleep(2000);
		
		CANsend.buf[0]=0x23;   //设置减速度
		CANsend.buf[1]=0x84;
		CANsend.buf[2]=0x60;
		CANsend.buf[3]=0x00;
		CANsend.buf[4]=speed_cut;//右8
		CANsend.buf[5]=speed_cut>>8; //左8
		CANsend.buf[6]=speed_cut>>16;
		CANsend.buf[7]=speed_cut>>24;
		if(Can0_Send_Msg(id,CANsend.buf,8))
		{
			if(Can0_Send_Msg(id,CANsend.buf,8)) return 1;
		}
		usleep(2000);
		
		CANsend.buf[0]=0x23;   //设置s1段运行速度
		CANsend.buf[1]=0x81;
		CANsend.buf[2]=0x60;
		CANsend.buf[3]=0x00;
		CANsend.buf[4]=speed1;//右8
		CANsend.buf[5]=speed1>>8; //左8
		CANsend.buf[6]=speed1>>16;
		CANsend.buf[7]=speed1>>24; 
		if(Can0_Send_Msg(id,CANsend.buf,8))
		{
			if(Can0_Send_Msg(id,CANsend.buf,8)) return 1;
		}
		usleep(2000);
		
		CANsend.buf[0]=0x23;   //设置s1段运行距离
		CANsend.buf[1]=0x7a;
		CANsend.buf[2]=0x60;
		CANsend.buf[3]=0x00;
		CANsend.buf[4]=Location.buf[0];
		CANsend.buf[5]=Location.buf[1];
		CANsend.buf[6]=Location.buf[2];
		CANsend.buf[7]=Location.buf[3];
		if(Can0_Send_Msg(id,CANsend.buf,8))
		{
			if(Can0_Send_Msg(id,CANsend.buf,8)) return 1;
		}
		usleep(2000);
			
		CANsend.buf[0]=0x23; //设置s2段运行速度
		CANsend.buf[1]=0xff;
		CANsend.buf[2]=0x60;
		CANsend.buf[3]=0x00;
		CANsend.buf[4]=speed2; //右8
		CANsend.buf[5]=speed2>>8; //左8
		CANsend.buf[6]=speed2>>16;
		CANsend.buf[7]=speed2>>24; 
		if(Can0_Send_Msg(id,CANsend.buf,8))
		{
			if(Can0_Send_Msg(id,CANsend.buf,8)) return 1;
		}
		usleep(2000);

		CANsend.buf[0]=0x2b;   //触发运动103F 专用模式
		CANsend.buf[1]=0x40;
		CANsend.buf[2]=0x60;
		CANsend.buf[3]=0x00;
		CANsend.buf[4]=0x3f;
		CANsend.buf[5]=0x10;
		CANsend.buf[6]=0x00;
		CANsend.buf[7]=0x00;
		if(Can0_Send_Msg(id,CANsend.buf,8))
		{
			if(Can0_Send_Msg(id,CANsend.buf,8)) return 1;
		}
		usleep(2000);
        
        
		if((fabs(g_can_data.Zrun) > 10)||(fabs(g_can_data.Hrun)>10)) 
		{           
			CANsend.flag=1; 
			RamData.can_sent_tm = 0;
		}else
		{
			if(++RamData.can_sent_tm>200)
			{               
                RamData.can_sent_tm = 0;
				// Err_commZ = 1;
			}
		}
	}
	return 0;
}