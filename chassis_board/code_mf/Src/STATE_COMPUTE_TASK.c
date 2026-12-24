//
// Created by 21481 on 2026/12/21.
//

#include "cmsis_os.h"
#include "GET_RC_TASK.h"
#include "STATE_COMPUTE_TASK.h"

void STATE_COMPUTE_TASK()
{
    while (1)
    {
        if (rcData.rc.s[1] == 2)
        {
            head_state = HAVE_HEAD;
        }
        else
        {
            head_state = NO_HEAD;
        }









        osDelay(1);
    }
}


