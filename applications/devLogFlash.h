
#ifndef __LOG_LIST_H
#define __LOG_LIST_H

void logListInit(void);
rt_int8_t logListRead(rt_uint16_t posi, void* buf, rt_uint16_t len);
rt_int8_t logListAdd(void* buf, rt_uint16_t len);
rt_int8_t logListDelete(void);

#endif
