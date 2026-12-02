#ifndef APP_H
#define APP_H

#ifdef __cplusplus
extern "C" {
#endif

void app_init(void);   /* dipanggil sekali dari main.c (USER CODE 2)   */
void app_loop(void);   /* dipanggil terus dari while(1) (USER CODE 3)  */

#ifdef __cplusplus
}
#endif

#endif
