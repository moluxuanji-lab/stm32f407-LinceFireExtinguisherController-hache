
#ifndef __DEV_UDISK_H
#define __DEV_UDISK_H

#include "dfs_posix.h"

rt_base_t fileOpen(char* filename);
rt_base_t fileWrite(void* buf,rt_uint16_t len);
void fileClose(void);

#endif
