#ifndef FILTER_LPF_H
#define FILTER_LPF_H

//Implementing first order EMA filter for now.

typedef struct 
{
   float alpha;
   float state;
} lpf_pt1_t;

void lpf_pt1_init(lpf_pt1_t *f, float cutoff_f , float dt);
float lpf_pt1_update(lpf_pt1_t *f, float input);
void lpf_pt1_reset(lpf_pt1_t *f, float value);

#endif
