#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "../../src/shuttle_core/src/app/local_task_resume.h"

static void TestRuntimeClassification(void)
{
    unsigned char errors[LOCAL_TASK_ERROR_BYTES] = {0};

    assert(LocalTaskResume_ClassifyRuntime(0, 1, 1, 0, errors) ==
           LOCAL_TASK_RUNTIME_READY);
    assert(LocalTaskResume_ClassifyRuntime(0, 1, 0, 0, errors) ==
           LOCAL_TASK_RUNTIME_PAUSED);
    assert(LocalTaskResume_ClassifyRuntime(0, 0, 1, 0, errors) ==
           LOCAL_TASK_RUNTIME_PAUSED);
    assert(LocalTaskResume_ClassifyRuntime(0, 1, 1, 1, errors) ==
           LOCAL_TASK_RUNTIME_FAILED);
    assert(LocalTaskResume_ClassifyRuntime(1, 1, 0, 0, errors) ==
           LOCAL_TASK_RUNTIME_PAUSED);

    errors[1] = 0x10; /* Err_scan */
    assert(LocalTaskResume_ClassifyRuntime(1, 1, 0, 0, errors) ==
           LOCAL_TASK_RUNTIME_PAUSED);
    errors[2] = 0x80; /* Err_scan_comm_timeout */
    assert(LocalTaskResume_ClassifyRuntime(1, 1, 0, 0, errors) ==
           LOCAL_TASK_RUNTIME_PAUSED);
    errors[3] = 0x01; /* Err_radar_comm_timeout */
    assert(LocalTaskResume_ClassifyRuntime(1, 1, 0, 0, errors) ==
           LOCAL_TASK_RUNTIME_PAUSED);

    errors[0] = 0x01; /* PES视角不分类车辆错误，任务阶段统一暂停 */
    assert(LocalTaskResume_ClassifyRuntime(1, 1, 0, 0, errors) ==
           LOCAL_TASK_RUNTIME_PAUSED);
}

static void TestJackAndLoadReconcile(void)
{
    assert(LocalTaskResume_IsJackStable(1));
    assert(LocalTaskResume_IsJackStable(2));
    assert(LocalTaskResume_IsJackStable(3));
    assert(!LocalTaskResume_IsJackStable(0));
    assert(!LocalTaskResume_IsJackStable(4));

    assert(LocalTaskResume_ReconcileLoad(1, 0, 2, 2) ==
           LOCAL_TASK_LOAD_RETRY);
    assert(LocalTaskResume_ReconcileLoad(1, 1, 2, 3) ==
           LOCAL_TASK_LOAD_COMPLETED);
    assert(LocalTaskResume_ReconcileLoad(1, 1, 2, 2) ==
           LOCAL_TASK_LOAD_INCONSISTENT);
    assert(LocalTaskResume_ReconcileLoad(1, 1, 0, 3) ==
           LOCAL_TASK_LOAD_INCONSISTENT);
    assert(LocalTaskResume_ReconcileLoad(1, 0, 0, 2) ==
           LOCAL_TASK_LOAD_INCONSISTENT);
    assert(LocalTaskResume_ReconcileLoad(1, 0, 2, 4) ==
           LOCAL_TASK_LOAD_INCONSISTENT);

    assert(LocalTaskResume_ReconcileLoad(0, 1, 0, 3) ==
           LOCAL_TASK_LOAD_RETRY);
    assert(LocalTaskResume_ReconcileLoad(0, 0, 0, 2) ==
           LOCAL_TASK_LOAD_COMPLETED);
    assert(LocalTaskResume_ReconcileLoad(0, 0, 0, 3) ==
           LOCAL_TASK_LOAD_INCONSISTENT);
    assert(LocalTaskResume_ReconcileLoad(0, 0, 2, 2) ==
           LOCAL_TASK_LOAD_INCONSISTENT);
    assert(LocalTaskResume_ReconcileLoad(0, 1, 2, 3) ==
           LOCAL_TASK_LOAD_INCONSISTENT);
    assert(LocalTaskResume_ReconcileLoad(0, 1, 0, 2) ==
           LOCAL_TASK_LOAD_INCONSISTENT);
}

int main(void)
{
    TestRuntimeClassification();
    TestJackAndLoadReconcile();
    puts("local_task_resume_test: PASS");
    return 0;
}
