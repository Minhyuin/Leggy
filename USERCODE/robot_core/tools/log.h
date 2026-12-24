#ifndef _LOG_H_
#define _LOG_H_
#ifdef __cplusplus
extern "C" {
#endif
#include "drv_conf.h"
#include "ext_flash.h"
#include "fatfs.h"
#include HAL_INCLUDE

// FATFS确定扇区大小用
#define PAGE_SIZE W25Qxx_PageSize
#define SECTOR_SIZE W25Qxx_SectorSize
#define SECTOR_COUNT (W25Qxx_FlashSize / W25Qxx_SectorSize)
#define BLOCK_SIZE (W25Qxx_BlockSize / W25Qxx_SectorSize)
#define FLASH_PAGES_PER_SECTOR (SECTOR_SIZE / PAGE_SIZE)
#define FILE_VALID_LICENSE_CODE (1145141919UL)
typedef enum {
  FILE_FLAG_TRUE = 43690,  // ->0b1010101010101010
  FILE_FLAG_FALSE = 21845, // ->0b0101010101010101
} FILE_FLAG_T;
typedef struct {
  uint32_t LICENSE_CODE;          // 避免有奇怪的数据
  FILE_FLAG_T STORAGE_START_FLAG; // 是否开始将数据存到外部存储介质中
                                  // 默认状态:FILE_FLAG_FALSE
  FIL _;                         // f_open打开的文件对象
  FILE_FLAG_T STORAGE_OVER_FLAG; // 是否成功被存到外部存储介质中
                                 // 默认状态:FILE_FLAG_TRUE

} file_t; // start&over的flag位置不能改
/**
 *
 * @if  start flag == true  && stop flag == true
 *      LOCAL_FILE_SYNC缓冲区数据的第一次写入未完成
 *      数据 不能 继续使用
 * @if  start flag == false && stop flag == true <- 正常的状态
 *      数据成功写入且缓冲区数据成功备份
 *      数据 可以 继续使用
 * @if  start flag == true  && stop flag == false
 *      LOCAL_FILE_SYNC缓冲区数据的第一次写入成功
 *      但用户同步数据未完成
 *      数据 必须 继续使用
 * @if  start flag == false && stop flag == false
 *      LOCAL_FILE_SYNC缓冲区数据的第一次写入成功
 *      且用户同步数据成功
 *      但LOCAL_FILE_SYNC缓冲区数据的第二次写入未完成
 *      数据 可以 继续使用
 */

#define FATFS_OFFSET_ADDRESS                                                   \
  (sizeof(file_t) + 0x100) // 给FATFS安排用的片外FLASH首地址

bool log_init(void);
bool log_read(uint8_t *buffer, uint32_t sec_pos, uint16_t sec_num);
bool log_write(const uint8_t *buffer, uint32_t sec_pos, uint16_t sec_num);
bool log_print(const uint8_t *pData, uint16_t len);
#ifdef __cplusplus
}
#endif
#endif