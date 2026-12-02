#include "straight_test.h"
#include <assert.h>
#include <stdio.h>

int main(void)
{
    assert(straight_yaw_command(0,0)==0);
    assert(straight_yaw_command(.15f,-.9f)>0);
    assert(straight_yaw_command(-.15f,.9f)<0);
    assert(straight_yaw_command(10,0)==STRAIGHT_TEST_MAX_OMEGA);
    assert(straight_yaw_command(-10,0)==-STRAIGHT_TEST_MAX_OMEGA);
    for(int i=-100;i<=100;i++){
        float w=straight_yaw_command(i*.01f,0);
        float v=straight_speed_command(w);
        float l=v-w*WHEEL_BASE_M/2,r=v+w*WHEEL_BASE_M/2;
        assert(l>=0 && r>=0 && l<=MAX_SPEED_MPS+.000001f && r<=MAX_SPEED_MPS+.000001f);
    }
    /* Kinematic perturbation check, including either sign of yaw disturbance. */
    for(int sign=-1;sign<=1;sign+=2){
        float heading=0,right_offset=0,open_heading=0,open_right=0;
        for(int i=0;i<250;i++){
            float disturbance=sign*(i<30?.5f:0);
            float w=straight_yaw_command(-heading,disturbance);
            heading+=(w+disturbance)*.01f;
            open_heading+=disturbance*.01f;
            right_offset+=straight_speed_command(w)*sinf(heading)*.01f;
            open_right+=MAX_SPEED_MPS*sinf(open_heading)*.01f;
        }
        assert(fabsf(heading)<.01f);
        assert(fabsf(right_offset)<fabsf(open_right)*.5f);
    }
    puts("Straight controller direction, speed bounds and kinematic perturbation checks passed.");
}
