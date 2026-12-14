#ifndef WIRELESS_COMMUNICATION_H_
#define WIRELESS_COMMUNICATION_H_

#include <stdint.h>
#include "sharedVariable.h"

/*
 * Function:  init_wifi_task
 * --------------------
 * Begins the WiFi code on core0 (the regular Arduino code runs on core1)
 */
void init_wifi_task();

/*
 * Function:  rest()\\
 * --------------------
 * idles for the requested timel; unlike delay this does not block
 * 
 * delay_ms:  delay in milliseconds.
 */
void rest(uint16_t delay_ms);
   


#endif /* INC_WIRELESS_COMMUNICATION_H_ */
