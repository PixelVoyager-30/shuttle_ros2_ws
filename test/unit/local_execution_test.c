#include <assert.h>
#include <pthread.h>
#include <stdio.h>
#include "../../src/shuttle_core/src/app/local_execution.h"

static pthread_mutex_t test_mutex = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t test_event = PTHREAD_COND_INITIALIZER;
static int phase, control_done;

static void* observe(void* unused)
{
    (void)unused;
    assert(!LocalExecution_TryAdmission());
    pthread_mutex_lock(&test_mutex);
    phase = 1;
    pthread_cond_signal(&test_event);
    pthread_mutex_unlock(&test_mutex);
    LocalExecution_BeginObservation();
    /* Observation can only see a complete control-cycle publication. */
    assert(control_done == 1);
    LocalExecution_EndObservation();
    return NULL;
}

int main(void)
{
    pthread_t reader;
    uint64_t first, second;
    LocalExecution_BeginControlCycle();
    assert(pthread_create(&reader, NULL, observe, NULL) == 0);
    pthread_mutex_lock(&test_mutex);
    while (!phase) pthread_cond_wait(&test_event, &test_mutex);
    pthread_mutex_unlock(&test_mutex);
    control_done = 1;
    LocalExecution_EndControlCycle();
    pthread_join(reader, NULL);

    assert(LocalExecution_TryAdmission());
    assert(LocalExecution_TryAdmission()); /* nested LocalMove -> RCS */
    first = LocalExecution_Accept();
    LocalExecution_EndAdmission();
    LocalExecution_EndAdmission();
    assert(LocalExecution_RequestAbort(first));
    assert(!LocalExecution_TryAdmission());
    assert(LocalExecution_TakeAbort());
    assert(!LocalExecution_TakeAbort());
    LocalExecution_Invalidate();
    assert(!LocalExecution_RequestAbort(first));
    assert(LocalExecution_TryAdmission());
    second = LocalExecution_Accept();
    LocalExecution_EndAdmission();
    assert(second != first);
    assert(!LocalExecution_RequestAbort(first));
    assert(LocalExecution_RequestAbort(second));
    LocalExecution_Invalidate(); /* reset invalidates queued abort */
    assert(!LocalExecution_TakeAbort());
    puts("local_execution_test: PASS");
    return 0;
}
