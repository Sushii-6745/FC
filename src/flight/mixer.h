#ifndef MIXER_H
#define MIXER_H

#include <stdbool.h>
#include <controller.h>

/*
    M_FL(CW)    M_FR(CCW)
       \       /
        \     /
         \   /
          \ /
          / \
         /   \ 
        /     \  
       /       \ 
    M_RL(CCW)   M_RR(CW)
*/
typedef struct{
    float m_fl;
    float m_fr;
    float m_rl;
    float m_rr;
} motor_cmd_t;

motor_cmd_t mix_quad_x(ctrl_output_t cmd, bool armed ,float idle_throttle);


#endif