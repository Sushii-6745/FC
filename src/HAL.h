#ifndef HAL_H
#define HAL_H
#include <params.h>
#include <comms/rc_data.h>

    #if MCU == 0
        #include <drivers/esp32c3/test.h>
    #elif MCU == 1
        #include <drivers/rp2040/test.h>
    #endif

void fc_startup();
rc_type_t get_data();
#endif