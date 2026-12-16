#ifndef _TCP_CLIENT_H
#define _TCP_CLIENT_H

#define LWIP_RX_BUFSIZE	300		//定义tcp client最大接收数据长度
typedef struct 
{
    unsigned char send_buf[500];
    unsigned short send_len;
}my_lwip_send_struct_t;
extern my_lwip_send_struct_t lwip_send_struct;


/**
 * @brief 初始化TCP客户端（创建线程）
 * @return 0成功，-1失败
 */
int Tcp_Client_Init(void);

/**
 * @brief 销毁TCP客户端
 */
void Tcp_Client_Close(void);



#endif
