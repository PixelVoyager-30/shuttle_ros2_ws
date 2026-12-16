#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include <termios.h>
#include <errno.h>
#include <time.h>
#include <sys/ioctl.h>
#include "pthread.h"
#include "io_rec.h"
#include "../../common/typestr.h"
#include "../../common/log.h"


// 全局变量
unsigned short IOstate = 0;
int IO_serial_fd = -1;
IO_rec_data_t IO;

// IO线程句柄
static pthread_t io_thread_id = 0;
// 线程运行标志
static volatile int io_thread_running = 0;
// 互斥锁
pthread_mutex_t IO_mutex;
// 互斥锁初始化标志
static volatile int io_mutex_initialized = 0;

// IO统计信息
typedef struct {
    unsigned long total_frames;      // 总帧数
    unsigned long crc_errors;        // CRC错误帧数
    unsigned long parse_errors;      // 解析错误帧数
    unsigned long read_errors;       // 读取错误次数
    unsigned long bytes_read;        // 总读取字节数
    time_t last_valid_time;          // 最后收到有效帧的时间戳
    int commu_timeout;               // 通讯超时标志（0-正常，1-超时）
} io_stats_t;

static io_stats_t io_stats = {0};

/**
 * @brief Modbus CRC16 计算函数（标准Modbus RTU CRC）
 * @param data - 待计算CRC的数据缓冲区
 * @param length - 数据长度
 * @return 计算得到的CRC16校验码
 */
unsigned short CRC16_MB(const unsigned char *data, unsigned int length) {
    unsigned short crc = 0xFFFF;
    unsigned int i, j;

    // 参数校验
    if (data == NULL || length == 0) {
        LOG_ERROR("Invalid parameters");
        return 0;
    }

    for (i = 0; i < length; i++) {
        crc ^= data[i];
        for (j = 0; j < 8; j++) {
            if (crc & 0x0001) {
                crc = (crc >> 1) ^ 0xA001;
            } else {
                crc = crc >> 1;
            }
        }
    }
    return crc;
}


/**
 * @brief 串口配置函数
 * @param fd - 串口文件描述符
 * @return 0-成功，-1-失败
 *
 * 该函数配置串口参数：波特率115200，8N1格式（8位数据位，无校验，1位停止位）。
 * 采用原始模式（非规范模式），关闭所有字符转换。
 */
static int configure_serial(int fd) {
    struct termios options;

    // 参数校验
    if (fd < 0) {
        LOG_ERROR("Invalid file descriptor %d", fd);
        return -1;
    }

    if (tcgetattr(fd, &options) != 0) {
        LOG_ERROR("tcgetattr failed");
        return -1;
    }

    // 配置波特率 115200
    cfsetispeed(&options, B115200);
    cfsetospeed(&options, B115200);

    // 8N1 配置（8位数据位，无校验，1位停止位）
    options.c_cflag &= ~PARENB;    // 无校验位
    options.c_cflag &= ~CSTOPB;    // 1位停止位
    options.c_cflag &= ~CSIZE;     // 清空数据位配置
    options.c_cflag |= CS8;        // 8位数据位
    options.c_cflag |= CREAD;      // 启用接收
    options.c_cflag |= CLOCAL;     // 忽略调制解调器控制线

    // 原始模式（非规范模式）- 关键修复：关闭所有字符转换
    options.c_lflag &= ~(ICANON | ECHO | ECHOE | ISIG | ICRNL | INLCR | IGNCR);
    options.c_oflag &= ~(OPOST | ONLCR | OCRNL | ONOCR | ONLRET);
    options.c_iflag &= ~(IXON | IXOFF | IXANY | ICRNL | INLCR | IGNCR);

    // 读取超时配置：VMIN=1（至少读1字节），VTIME=2（200ms超时）
    options.c_cc[VMIN] = 1;
    options.c_cc[VTIME] = 2;

    // 清空缓冲区并应用配置
    tcflush(fd, TCIOFLUSH);
    if (tcsetattr(fd, TCSANOW, &options) != 0) {
        LOG_ERROR("tcsetattr failed");
        return -1;
    }

    LOG_INFO("Serial port configured (115200 8N1)\n");
    return 0;
}

/**
 * @brief 打开并配置串口
 * @return 无返回值
 *
 * 该函数打开串口设备文件并配置串口参数。
 * 如果打开或配置失败，会打印错误信息并退出程序。
 */
void open_set_serial_4852() {
    // 防止重复打开
    if (IO_serial_fd >= 0) {
        LOG_INFO("Serial port already opened (fd=%d)\n", IO_serial_fd);
        return;
    }

    // 打开串口设备（读写模式、非控制终端、非阻塞模式）
    IO_serial_fd = open(SERIAL_4853_DEV, O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (IO_serial_fd < 0) {
        LOG_ERROR("Failed to open %s", SERIAL_4853_DEV);
        exit(EXIT_FAILURE);
    }

    LOG_INFO("Serial port %s opened (fd=%d)\n", SERIAL_4853_DEV, IO_serial_fd);

    // 配置串口参数
    if (configure_serial(IO_serial_fd) < 0) {
        fprintf(stderr, "io.c: open_set_serial_4852 - Failed to configure serial port\n");
        close(IO_serial_fd);
        IO_serial_fd = -1;
        exit(EXIT_FAILURE);
    }

    LOG_INFO("Serial port configured successfully\n");
}


/**
 * @brief 解析 GD 传感器数据（新协议，带CRC校验）
 * @param data - 接收到的数据缓冲区
 * @param length - 数据长度（必须是9字节：0x03 0x03 0x04 + 4字节数据 + 2字节CRC）
 * @return 1-解析成功，0-解析失败
 *
 * 新协议 GD->Linux 帧格式（9字节）：
 *   [0] 从机地址 0x03
 *   [1] 功能码   0x03
 *   [2] 数据长度 0x04
 *   [3] 数据1 光电状态1（bit0-前提升机到位, bit1-后提升机到位, bit2-前上方托盘, bit3-后上方托盘,
 *                              bit4-横行左, bit5-横行右, bit6-直行前, bit7-直行后）
 *   [4] 数据2 光电状态2（bit0-数孔前, bit1-数孔后, bit2-前顶升下限位, bit3-前顶升中限位, bit4~7-预留）
 *   [5] 数据3 光电状态3（bit0-预留, bit1-外部急停, bit2~3-预留, bit4-外部电源检测, bit5~7-预留）
 *   [6] 数据4 预留
 *   [7] CRC高8位
 *   [8] CRC低8位
 * CRC从地址开始计算（即data[0]~data[6]共7字节）
 */
static int parse_sensor_data(unsigned char *data, int length) {

    // 参数校验
    if (data == NULL) {
        fprintf(stderr, "io.c: parse_sensor_data error - NULL data pointer\n");
        io_stats.parse_errors++;
        return 0;
    }

    if (length != 9) {
        io_stats.parse_errors++;
        return 0;
    }

    // 校验帧头
    if (data[0] != 0x03 || data[1] != 0x03 || data[2] != 0x04) {
        io_stats.parse_errors++;
        return 0;
    }

    // CRC校验
    unsigned char crc_low = data[7];    // CRC低字节
    unsigned char crc_high = data[8];   // CRC高字节
    unsigned short received_crc = (crc_high << 8) | crc_low;
    unsigned short calculated_crc = CRC16_MB(&data[0], 7);

    if (received_crc != calculated_crc) {
        io_stats.crc_errors++;
        return 0;
    }

    IOstate = data[3]<<24 | data[4]<<16 | data[5]<<8 | data[6];

    // 提取各 bit
    unsigned char d1 = data[3];  // 光电状态1
    unsigned char d2 = data[4];  // 光电状态2
    unsigned char d3 = data[5];  // 光电状态3
    unsigned char d4 = data[6];  // 光电状态4

    // 加锁保护数据更新
    if (pthread_mutex_lock(&IO_mutex) != 0) {
        LOG_ERROR("Failed to lock IO_mutex");
        io_stats.parse_errors++;
        return 0;
    }

    // --- 数据1 (d1) 解析 ---
    IO.ElevatorFront   = (d1 >> 0) & 0x01;   // bit0: 前方提升机到位检测
    IO.ElevatorBack    = (d1 >> 1) & 0x01;   // bit1: 后方提升机到位检测
    IO.Front_thing     = (d1 >> 2) & 0x01;   // bit2: 前上方托盘检测 (1=检测到)
    IO.Back_thing      = (d1 >> 3) & 0x01;   // bit3: 后上方托盘检测 (1=检测到)
    IO.CrossLeft        = (d1 >> 4) & 0x01;   // bit4: 横行左 (1=检测到)
    IO.CrossRight       = (d1 >> 5) & 0x01;   // bit5: 横行右 (1=检测到)
    IO.StraightPostion1 = (d1 >> 6) & 0x01;   // bit6: 直行前 (1=检测到)
    IO.StraightPostion2 = (d1 >> 7) & 0x01;   // bit7: 直行后 (1=检测到)

    IO.Hole_math_X  = ((d2 >> 0) & 0x01);   // bit0: 数孔前 
    IO.Hole_math_Y  = ((d2 >> 1) & 0x01) ;   // bit1: 数孔后 
    IO.Rise_F_D     = (d2 >> 2) & 0x01;          // bit2: 前顶升下限位 (1=触发)
    IO.Rise_F_M = (d2 >> 3) & 0x01;              // bit3: 前顶升中限位

    // --- 数据3 (d3) 解析 ---
    IO.EmergStop    = (d3 >> 1) & 0x01;              // bit1: 外部急停
    IO.ExPowerDetect = (d3 >> 4) & 0x01;             // bit4: 外部电源检测

    IO.commu_timeout = 0;  // 收到有效数据，清除超时标志
    // 解锁
    pthread_mutex_unlock(&IO_mutex);

    io_stats.total_frames++;
    io_stats.last_valid_time = time(NULL);  // 更新最后有效帧时间戳
    io_stats.commu_timeout = 0;             // 收到有效数据，清除超时标志

    // LOG_INFO("IO state: valid frame! cnt=%lu\n", io_stats.total_frames);
    return 1;
}

/**
 * @brief 安全读取指定长度数据（带重试机制）
 * @param fd - 串口文件描述符
 * @param buf - 接收缓冲区
 * @param len - 需要读取的字节数
 * @param max_retry - 最大重试次数
 * @return 实际读取的字节数，失败返回-1
 *
 * 该函数使用循环读取机制，支持非阻塞模式下的重试，
 * 确保读取指定长度的数据。
 */
static int safe_read_serial(int fd, unsigned char *buf, int len, int max_retry) {
    int total_read = 0;
    int retry = 0;
    int read_bytes;

    // 参数校验
    if (fd < 0 || buf == NULL || len <= 0) {
        LOG_ERROR("invalid parameters");
        return -1;
    }

    while (total_read < len && retry < max_retry) {
        read_bytes = read(fd, buf + total_read, len - total_read);
        if (read_bytes > 0) {
            total_read += read_bytes;
        } else if (read_bytes == 0) {
            // 读取到文件结束（EOF）
            break;
        } else {
            // read_bytes < 0
            if (errno == EAGAIN || errno == EWOULDBLOCK) {
                // 非阻塞模式下暂时无数据，重试
                retry++;
                usleep(10000); // 10ms延时后重试
            } else {
                // 真实的读取错误
                LOG_ERROR("Read serial error");
                return -1;
            }
        }
    }

    return total_read;
}

/**
 * @brief 批量读取并解析 GD IO 数据（新协议，9字节帧）
 * @return 成功解析的帧数量
 *
 * 新协议帧格式（9字节）：0x03 0x03 0x04 + 4字节数据 + 2字节CRC
 * 使用状态机逐字节匹配帧头（0x03 0x03 0x04），然后读取剩余6字节并解析。
 * 支持帧头重叠匹配。
 */
static int read_IO_data()
{
    unsigned char frame[9] = {0};
    unsigned char buffer[256];  // 批量读取缓冲区
    int buffer_size, buffer_pos;
    int frame_header_state = 0; // 0:等待第一个0x03, 1:等待第二个0x03, 2:等待数据长度0x04
    int frames_parsed = 0;      // 成功解析的帧数
    const int max_bytes = 512;  // 单次最大处理字节数（防止无限循环）
    int bytes_processed = 0;

    // 参数校验
    if (IO_serial_fd < 0) {
        LOG_ERROR("serial port not opened");
        return 0;
    }

    // 批量读取数据
    buffer_size = read(IO_serial_fd, buffer, sizeof(buffer));
    if (buffer_size <= 0) {
        // 无数据或读取错误
        if (buffer_size < 0 && errno != EAGAIN && errno != EWOULDBLOCK) {
            io_stats.read_errors++;
        }
        return 0;
    }

    io_stats.bytes_read += buffer_size;

    // 逐字节解析状态机
    for (buffer_pos = 0; buffer_pos < buffer_size && bytes_processed < max_bytes; buffer_pos++, bytes_processed++) {
        unsigned char byte = buffer[buffer_pos];

        switch (frame_header_state) {
            case 0: // 等待第一个0x03（从机地址）
                if (byte == 0x03) {
                    frame[0] = byte;
                    frame_header_state = 1;
                }
                break;

            case 1: // 等待第二个0x03（功能码）
                if (byte == 0x03) {
                    frame[1] = byte;
                    frame_header_state = 2;
                } else {
                    // 匹配失败，支持帧头重叠匹配
                    frame_header_state = (byte == 0x03) ? 1 : 0;
                    frame[0] = (byte == 0x03) ? byte : 0;
                }
                break;

            case 2: // 等待数据长度字段（0x04）
                if (byte == 0x04) {
                    frame[2] = byte;

                    // 计算需要从buffer中读取的剩余字节数（数据4字节 + CRC 2字节 = 6字节）
                    int bytes_needed = 6;
                    int bytes_available = buffer_size - buffer_pos - 1;
                    int bytes_from_buffer = (bytes_available >= bytes_needed) ? bytes_needed : bytes_available;
                    int bytes_from_serial = bytes_needed - bytes_from_buffer;

                    // 从buffer复制可用数据
                    if (bytes_from_buffer > 0) {
                        memcpy(&frame[3], &buffer[buffer_pos + 1], bytes_from_buffer);
                        buffer_pos += bytes_from_buffer;
                    }

                    // 如果buffer不足，从串口补充读取
                    if (bytes_from_serial > 0) {
                        int read_bytes = safe_read_serial(IO_serial_fd, &frame[3 + bytes_from_buffer], bytes_from_serial, 3);
                        if (read_bytes != bytes_from_serial) {
                            LOG_ERROR("Failed to read frame body: expected %d bytes from serial, got %d",bytes_from_serial, read_bytes);
                            frame_header_state = 0;
                            memset(frame, 0, sizeof(frame));
                            continue;
                        }
                    }

                    // 解析完整帧（9字节）
                    if (parse_sensor_data(frame, 9)) {
                        frames_parsed++;
                    }

                    // 重置状态
                    frame_header_state = 0;
                    memset(frame, 0, sizeof(frame));
                } else {
                    // 帧头匹配失败，支持重叠匹配
                    frame_header_state = (byte == 0x03) ? 1 : 0;
                    frame[0] = (byte == 0x03) ? byte : 0;
                }
                break;
        }
    }

    // 达到最大字节数限制时输出警告
    if (bytes_processed >= max_bytes) {
        LOG_ERROR("Reached max bytes limit (%d), possible data overflow", max_bytes);
    }

    return frames_parsed;
}



/**
 * @brief Modbus 发送函数（调试用）
 * @param data - 待发送的数据缓冲区
 * @param len - 数据长度
 * @return 发送的字节数，失败返回-1
 *
 * 该函数发送Modbus RTU格式数据，自动添加CRC校验码。
 * 调试模式会打印发送的帧内容。
 */
static int send_modbus_frame(unsigned char *data, int len) {
    // 参数校验
    if (IO_serial_fd < 0) {
        LOG_ERROR("serial port not opened");
        return -1;
    }

    if (data == NULL || len <= 0 || len > 254) {
        LOG_ERROR("invalid parameters");
        return -1;
    }

    unsigned char send_buf[256] = {0};
    memcpy(send_buf, data, len);

    // 计算CRC（低字节在前）
    unsigned short crc = CRC16_MB(data, len);
    send_buf[len] = crc & 0xFF;    // 低字节
    send_buf[len+1] = crc >> 8;    // 高字节

    //打印发送帧（调试用）
    LOG_INFO("Sending Modbus frame: ");
    for (int i=0; i<len+2; i++) {
        LOG_INFO("%02X ", send_buf[i]);
    }
    LOG_INFO("");

    tcflush(IO_serial_fd, TCOFLUSH);
    ssize_t sent_bytes = write(IO_serial_fd, send_buf, len+2);
    if (sent_bytes < 0) {
        perror("io.c: send_modbus_frame - Write serial failed");
        return -1;
    }

    tcdrain(IO_serial_fd);
    // printf("io.c: Sent %zd bytes successfully\n", sent_bytes);
    return (int)sent_bytes;
}

/**
 * @brief 发送读寄存器请求（调试用）
 * @param slave_addr - 从站地址
 * @param reg_start - 起始寄存器地址
 * @param reg_count - 读取寄存器数量
 * @return 发送的字节数，失败返回-1
 *
 * 该函数构建Modbus读寄存器请求帧（功能码0x03）并发送。
 */
static int send_modbus_read_request(unsigned char slave_addr, unsigned short reg_start, unsigned short reg_count) {
    unsigned char req_data[6] = {0};
    req_data[0] = slave_addr;
    req_data[1] = 0x03;
    req_data[2] = reg_start >> 8;
    req_data[3] = reg_start & 0xFF;
    req_data[4] = reg_count >> 8;
    req_data[5] = reg_count & 0xFF;

    return send_modbus_frame(req_data, 6);
}

/**
 * @brief 发送 GD 控制报文（20ms周期）
 *
 * 报文格式：0x03 0x03 0x03 + 数据1(固态继电器) + 数据2(蜂鸣器) + 数据3(灯带颜色) + CRC(2byte)
 * CRC从数据1开始计算（即data[3]~data[5]共3字节）
 */
static void send_gd_control_frame(void)
{
    // 串口未打开时不发送
    if (IO_serial_fd < 0) {
        LOG_ERROR("serial port not opened (fd=%d)", IO_serial_fd);
        return;
    }
    unsigned char frame[8] = {0};

    // 帧头
    frame[0] = 0x03;  // 从机地址
    frame[1] = 0x03;  // 功能码
    frame[2] = 0x03;  // 数据长度

    // 加锁读取 GD 控制变量，避免竞态
    pthread_mutex_lock(&RamData_mutex);
    frame[3] = RamData.gd_relay;
    frame[4] = RamData.gd_buzzer;
    frame[5] = RamData.gd_led;
    pthread_mutex_unlock(&RamData_mutex);

    // CRC校验
    unsigned short crc = CRC16_MB(&frame[0], 6);
    frame[6] = crc & 0xFF;    // CRC低字节
    frame[7] = crc >> 8;      // CRC高字节

    // 打印发送报文（调试用）
    // printf("io.c: GD control frame: ");
    // for (int i = 0; i < 8; i++) {
    //     printf("%02X ", frame[i]);
    // }
    // printf("\n");

    // 发送数据
    tcflush(IO_serial_fd, TCOFLUSH);
    ssize_t sent_bytes = write(IO_serial_fd, frame, 8);
    if (sent_bytes < 0) {
        LOG_ERROR("write failed");
        return;
    }
    if (sent_bytes != 8) {
        LOG_ERROR("short write: expected 8, sent %zd", sent_bytes);
    }
    tcdrain(IO_serial_fd);
}

/**
 * @brief 关闭串口
 *
 * 该函数关闭串口文件描述符。
 */
static void close_4852_serial() {
    if (IO_serial_fd > 0) {
        close(IO_serial_fd);
        IO_serial_fd = -1;
        LOG_INFO("Serial port closed");
    }
}


/**
 * @brief IO数据接收线程函数
 * @param arg - 线程参数（未使用）
 * @return NULL
 *
 * 该函数在一个独立的线程中持续运行，周期性读取串口数据并更新IO状态。
 */
static void* io_thread(void *arg)
{
    LOG_INFO("IO receive thread started");

    unsigned long last_stats_time = time(NULL);
    unsigned long last_frames = 0;
    unsigned long last_bytes = 0;
    const int TIMEOUT_SECONDS = 10;  // 通讯超时时间：10秒
    unsigned char gd_send_cnt = 0;   // GD控制报文发送计数器（5ms*4=20ms）
    io_stats.last_valid_time = time(NULL);

    while (io_thread_running) {
        int frames = read_IO_data();  // 批量读取并解析IO（先接收，避免485半双工冲突）

        // 定时20ms发送GD控制报文（接收后再发送）
        if (++gd_send_cnt >= 20) {
            gd_send_cnt = 0;
            send_gd_control_frame();
        }

        // 检测通讯超时
        time_t current_time = time(NULL);

        // 已收到过有效帧，检查是否超时
        if (current_time - io_stats.last_valid_time >= TIMEOUT_SECONDS) 
        {
            io_stats.commu_timeout = 1;
        }
        
        // 更新 IO 结构体中的超时标志
        if (io_stats.commu_timeout) {
            if (pthread_mutex_lock(&IO_mutex) == 0) {
                IO.commu_timeout = 1;
                pthread_mutex_unlock(&IO_mutex);
            }
        }

        // 每秒打印一次统计信息
//        if (current_time != last_stats_time) {
//            unsigned long fps = io_stats.total_frames - last_frames;
//            unsigned long bps = io_stats.bytes_read - last_bytes;
//            printf("io.c: FPS=%lu, B/s=%lu | Total: %lu frames, %lu CRC errors, %lu parse errors, %lu read errors | Timeout: %s\n",
//                   fps, bps, io_stats.total_frames, io_stats.crc_errors,
//                   io_stats.parse_errors, io_stats.read_errors,
//                   io_stats.commu_timeout ? "YES" : "NO");
//            last_stats_time = current_time;
//            last_frames = io_stats.total_frames;
//            last_bytes = io_stats.bytes_read;
//        }
        //每秒打印统计IO数据
//        if (current_time != last_stats_time) {
//            printf("io.c: Front_thing=%d, Back_thing=%d, CrossLeft=%d, CrossRight=%d, StraightPostion1=%d, StraightPostion2=%d, Hole_math_X=%d, Hole_math_Y=%d, Rise_F_D=%d, commu_timeout=%d\n",
//                   IO.Front_thing, IO.Back_thing, IO.CrossLeft, IO.CrossRight, IO.StraightPostion1, IO.StraightPostion2,
//                   IO.Hole_math_X, IO.Hole_math_Y, IO.Rise_F_D, IO.commu_timeout);
//            last_stats_time = current_time;
//        }

        usleep(1000);  // 1ms周期
    }

    LOG_INFO("IO receive thread stopped");
    return NULL;
}

/**
 * @brief 初始化互斥锁
 * @return 0-成功，-1-失败
 */
static int init_io_mutex(void)
{
    // 防止重复初始化
    if (io_mutex_initialized) {
        fprintf(stderr, "io.c: init_io_mutex warning - mutex already initialized\n");
        return -1;
    }

    if (pthread_mutex_init(&IO_mutex, NULL) != 0) {
        perror("io.c: init_io_mutex - Failed to init mutex");
        return -1;
    }

    io_mutex_initialized = 1;
    printf("io.c: IO mutex initialized successfully\n");

    return 0;
}

/**
 * @brief 销毁互斥锁
 * @return 0-成功，-1-失败
 */
static int destroy_io_mutex(void)
{
    if (!io_mutex_initialized) {
        fprintf(stderr, "io.c: destroy_io_mutex warning - mutex not initialized\n");
        return -1;
    }

    if (pthread_mutex_destroy(&IO_mutex) != 0) {
        perror("io.c: destroy_io_mutex - Failed to destroy mutex");
        return -1;
    }

    io_mutex_initialized = 0;
    printf("io.c: IO mutex destroyed successfully\n");

    return 0;
}

/**
 * @brief 创建IO接收线程
 * @return 0-成功，-1-失败
 *
 * 该函数创建一个独立线程来接收串口IO数据。
 * 线程会周期性读取串口数据，直到调用Stop_IO_Thread()。
 */
static int Create_IO_Thread(void)
{
    // 防止重复创建线程
    if (io_thread_running) {
        fprintf(stderr, "io.c: Create_IO_Thread warning - thread already running\n");
        return -1;
    }

    // 设置线程运行标志
    io_thread_running = 1;

    // 创建接收线程
    if (pthread_create(&io_thread_id, NULL, io_thread, NULL) != 0) {
        perror("io.c: Create_IO_Thread - pthread_create error");
        io_thread_running = 0;
        return -1;
    }

    printf("io.c: IO receive thread created successfully (thread_id=%lu)\n",
           (unsigned long)io_thread_id);

    return 0;
}

/**
 * @brief 停止IO接收线程
 * @return 0-成功，-1-失败
 *
 * 该函数停止IO接收线程并等待线程退出。
 */
static int Stop_IO_Thread(void)
{
    if (!io_thread_running) {
        fprintf(stderr, "io.c: Stop_IO_Thread warning - thread not running\n");
        return -1;
    }

    // 设置停止标志
    io_thread_running = 0;

    // 等待线程退出
    if (pthread_join(io_thread_id, NULL) != 0) {
        perror("io.c: Stop_IO_Thread - pthread_join error");
        return -1;
    }

    io_thread_id = 0;
    printf("io.c: IO receive thread stopped successfully\n");

    return 0;
}






////////////////////////接口函数///////////////////////////////
/**
 * @brief 初始化IO系统
 * @return 0-成功，-1-失败
 *
 * 该函数会按顺序初始化互斥锁、打开串口，并创建接收线程。
 * 如果任一初始化失败，会清理已分配的资源。
 */
int IO_Init(void)
{
    // 1. 首先初始化互斥锁（在串口打开之前）
    if (init_io_mutex() != 0) {
        LOG_ERROR("IO_Init failed to initialize mutex");
        return -1;
    }

    // 2. 打开串口
    open_set_serial_4852();
    if (IO_serial_fd < 0) {
        LOG_ERROR("IO_Init failed to open serial port");
        destroy_io_mutex();
        return -1;
    }

    // 3. 创建线程处理串口通信
    if (Create_IO_Thread() != 0) {
        LOG_ERROR("IO_Init failed to create IO thread");
        close_4852_serial();
        destroy_io_mutex();
        return -1;
    }

    LOG_INFO("IO system initialized successfully (fd=%d)", IO_serial_fd);

    return 0;
}

/**
 * @brief 关闭IO系统并释放资源
 *
 * 该函数会停止接收线程、关闭串口文件描述符，
 * 并销毁互斥锁。
 */
void IO_Close(void)
{
    // 1. 停止IO接收线程
    if (io_thread_running) {
        Stop_IO_Thread();
    }

    // 2. 关闭串口
    close_4852_serial();

    // 3. 销毁互斥锁
    destroy_io_mutex();

    LOG_INFO("IO system deinitialized");
}

/**
 * @brief 获取IO状态
 * @param data - 输出参数，用于存储IO数据
 * @return 0-成功，-1-失败
 *
 * 该函数通过指针参数返回IO数据，避免返回值带来的性能损耗。
 */
int Get_IO_Data(IO_rec_data_t *data)
{
    // 参数校验
    if (data == NULL) {
        fprintf(stderr, "io.c: Get_IO_Data error - data is NULL\n");
        return -1;
    }

    // 加锁
    if (pthread_mutex_lock(&IO_mutex) != 0) {
        fprintf(stderr, "io.c: Get_IO_Data error - Failed to lock IO_mutex\n");
        memset(data, 0, sizeof(IO_rec_data_t));
        return -1;
    }

    *data = IO;

    // 解锁
    pthread_mutex_unlock(&IO_mutex);

    return 0;
}




/**
 * @brief IO数据测试函数（用于调试）
 *
 * 该函数初始化IO系统并持续打印IO状态数据。
 */
void main_iotest()
//void main()
{
    IO_rec_data_t io_data;
    int ret;

    printf("io.c: ===== IO Data Test Start =====\n");

    // 初始化IO系统
    ret = IO_Init();
    if (ret != 0) {
        fprintf(stderr, "io.c: main_iotest - IO_Init failed\n");
        return;
    }

    printf("io.c: Reading IO data...\n");
    printf("Front_thing | Back_thing | CrossLeft | CrossRight | StraightPos1 | StraightPos2 | Hole_X | Hole_Y | Rise_F_D | Timeout\n");
    printf("-----------|------------|-----------|------------|--------------|--------------|--------|--------|----------|---------\n");

    unsigned long last_print_time = time(NULL);
    int frame_count = 0;

    // 持续读取并打印IO数据
    while (1) {
        ret = Get_IO_Data(&io_data);
        if (ret == 0) {
            frame_count++;
            printf("%d | %d | %d | %d | %d | %d | %d | %d | %d | %7s\n",
                   io_data.Front_thing,
                   io_data.Back_thing,
                   io_data.CrossLeft,
                   io_data.CrossRight,
                   io_data.StraightPostion1,
                   io_data.StraightPostion2,
                   io_data.Hole_math_X,
                   io_data.Hole_math_Y,
                   io_data.Rise_F_D,
                   io_data.commu_timeout ? "YES" : "NO");
        } else {
            fprintf(stderr, "io.c: main_iotest - Failed to get IO data\n");
        }

        // 每秒统计打印一次
        unsigned long current_time = time(NULL);
        if (current_time != last_print_time) {
            printf("io.c: [Stats] %d frames in last second | Total: %lu frames, %lu CRC errors, %lu parse errors, %lu read errors, %lu bytes | Commu Timeout: %s\n",
                   frame_count, io_stats.total_frames, io_stats.crc_errors,
                   io_stats.parse_errors, io_stats.read_errors, io_stats.bytes_read,
                   io_stats.commu_timeout ? "YES" : "NO");
            frame_count = 0;
            last_print_time = current_time;
        }

        usleep(500000); // 500ms
    }

    // 清理资源（实际上不会执行到这里，因为上面是无限循环）
    IO_Close();
}