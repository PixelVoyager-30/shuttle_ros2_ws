#ifndef RCS_LOCAL_H
#define RCS_LOCAL_H
/* 本地RCS协议帧的受理入口；返回0表示受理或重复帧，1表示拒绝。 */
unsigned char RcsAcceptLocalFrame(const unsigned char* buf, int len);
#endif
