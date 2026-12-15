#include "typestr.h"


pthread_mutex_t RamData_mutex;
strramdata RamData;
strflashinfo FlashInfo = {0};  // 初始化为0
can_data_t          g_can_data;
IO_rec_data_t       g_IO;
distance_data_t     g_distance_data;
WebFlag             g_web_data;
scan_data_t			g_scan_data;
Battery_t			g_battery_data;

unsigned char Alarm_state ;

unsigned char StrCmp(const unsigned char *buf,const unsigned char *buf2, unsigned char Lth) 
{
	do	{
		if(*buf++!=*buf2++) {
			return 1;
		}
	}while(--Lth);
	return 0;	
}

void CopyRam(unsigned char *str,unsigned char *dst,unsigned short len)
{
	while(len--)
	{
		*dst++=*str++;
	}
}
void RevCopyRam(unsigned char *str,unsigned char *dst,unsigned short len)
{
	while(len--)
	{
		*dst++ = str[len];
	}
}
void ClrRam(unsigned char *str,unsigned short len)
{
	while(len--)
	{
		*str++ = 0;
	}
}




