#ifndef _MOTOR_H
#define _MOTOR_H


#define postion_touch_on  1
#define postion_touch_off 0



//电机基础配置
unsigned char motor_enble(unsigned short value,unsigned short id);
unsigned char motor_clear_count(unsigned short id);
unsigned char motor_stop(unsigned char enabe,unsigned short id);
unsigned char motor_jog(int speed,unsigned short id);
unsigned char motor_set_stop_dec(unsigned int deceleration, unsigned short id);
unsigned char motor_set_acc_speed(unsigned int a_speed,unsigned short id);
unsigned char motor_set_dec_speed(unsigned int dec_speed,unsigned short id);
unsigned char motor_can_wakeup(void);
unsigned char motor_ModeOne(float acc,float dec,float speed,float add,unsigned short id);
unsigned char motor_ModeTwo(float acc,float dec,float speed,float add,unsigned short id);


#endif
