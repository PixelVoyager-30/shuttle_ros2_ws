#ifndef LOCAL_MOVE_H
#define LOCAL_MOVE_H

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    int x; // 点位x坐标
    int y; // 点位y坐标
    int z; // 点位所在层
} LocalMovePoint;

enum
{
    LOCAL_MOVE_ERROR = -1,     // 参数、方向或距离错误，重试不会成功
    LOCAL_MOVE_BUSY = 0,       // 车辆忙、状态不允许或任务被拒绝，可稍后重试
    LOCAL_MOVE_DISPATCHED = 1  // 点段任务已经成功下发
};

enum
{
    LOCAL_LOAD_PICKUP = 5,  // RCS取货/顶升任务类型
    LOCAL_LOAD_DROPOFF = 6  // RCS放货/下降任务类型
};

int LocalMove_Dispatch(const LocalMovePoint* start,
                       const LocalMovePoint* end,
                       int hasrack, int destination_junction);

int LocalLoadAction_Dispatch(const LocalMovePoint* point,
                             int action, int destination_junction);

#ifdef __cplusplus
}
#endif

#endif // LOCAL_MOVE_H
