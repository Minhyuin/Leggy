#include "log.h"
#include "base/drv_flash.h"
#include "stdio.h"
#include "stdlib.h"
#include "usbd_storage_if.h"
#include "util.h"
#include <string.h>

#pragma diag_suppress 870

/***************************************************/

#if 1 // 使能该.c文件的串口打印,提高置零后的代码运行效率
#define LOG_INIT_PRINTF(...) pap_text2(log_init, __VA_ARGS__)
#else
#define LOG_INIT_PRINTF(...) //

#endif

#if 1
#define LOG_PRINT_DEBUG(...)                                                   \
  do {                                                                         \
    static uint32_t last_err_tick = 0;                                         \
    if (HAL_GetTick() - last_err_tick > 100) {                                 \
      last_err_tick = HAL_GetTick();                                           \
      print("{log_debug}"__VA_ARGS__);                                         \
    }                                                                          \
  } while (0)
// LOG_INIT_PRINTF(__VA_ARGS__);// 避免自嵌套调用log_print
#else
#define LOG_PRINT_DEBUG(...) //

#endif

#if 0
#define LOG_DRV_PRINTF(...) printf(__VA_ARGS__)
#else
#define LOG_DRV_PRINTF(...) //

#endif

/***************************************************/

#define MAX_MKFS_CNT 2 // 最大挂载系统次数
#define CONFIG_FILE_NAME "!!!LOG_CONFIG.txt"
// 通用的配置文件,任意非中文名称均可
extern char USERPath[4];
static uint8_t workspace[_MAX_SS] = {0};
unsigned int fnum = 0;
file_t file = {0};

FATFS FatFS;                          // 存储设备FatFS对象
#define LOG_SYNC_DT 2000              // 两秒同步一次
static char rw[sizeof(file_t)] = {0}; // 读写缓冲区,具体详见以下
// 写入数据前都需要先传进此片内存并写进备份后,再发给FATFS所管控的地址区域
// 避免写入片外flash的时候中途掉电,导致FATFS部分的数据全是乱码
// 内存分配:
// [        FILE_BUFFER   ,     FATFS       ]
//         ///       \\\          
// [ FILE_DATA , FLAG , reserve ]

/***************************************************/

/**
 * @brief 文件系统将数据写入存储介质的函数,在FATFS\Target\user_diskio.c中调用
 * @param buffer 数据指针
 * @param sec_pos 扇区大小,一个扇区4096字节(cubemx中配置)
 * @param sec_num 数据需要用的扇区数
 * @return true 操作成功
 * @return false 操作失败
 */
bool log_read(uint8_t *buffer, uint32_t sec_pos, uint16_t sec_num) {
  // 扇区编号左移12位得绝对起始地址
  uint64_t globalAddr = (sec_pos << 12) + FATFS_OFFSET_ADDRESS;
  // 字节个数，左移12位就是乘4096，每个扇有4096字节
  uint16_t byteCount = sec_num << 12; //
  LOG_DRV_PRINTF("\tFATFS原始传入扇区号:%ld\r\n", sec_pos);
  LOG_DRV_PRINTF("\tFATFS读%lfMB位置\n", (double)globalAddr / 0x100000);
  // 读取数据
  int8_t RES = FLASH_RD_BUF((uint8_t *)buffer, globalAddr, byteCount);
  LOG_DRV_PRINTF("\t驱动返回%d\n", RES);
  if (RES == FLASH_RW_OK) {
    return true;
  } else {
    return false;
  }
}
/**
 * @brief 文件系统从存储介质读取数据的函数,在FATFS\Target\user_diskio.c中调用
 * @param buffer 数据指针
 * @param sec_pos 扇区大小,一个扇区4096字节(cubemx中配置)
 * @param sec_num 数据需要用的扇区数
 * @return true 操作成功
 * @return false 操作失败
 */
bool log_write(const uint8_t *buffer, uint32_t sec_pos, uint16_t sec_num) {
  // 扇区编号左移12位得绝对起始地址
  uint64_t globalAddr = (sec_pos << 12) + FATFS_OFFSET_ADDRESS;
  // 字节个数，左移12位就是乘4096，每个扇有4096字节
  uint16_t byteCount = sec_num << 12; //
  LOG_DRV_PRINTF("\tFATFS原始传入扇区号:%ld\r\n", sec_pos);
  LOG_DRV_PRINTF("\tFATFS写%lfMB位置\n", (double)globalAddr / 0x100000);
  // 写入数据
  int8_t RES = FLASH_WT_BUF((uint8_t *)buffer, globalAddr, byteCount);
  LOG_DRV_PRINTF("\t驱动返回%d\n", RES);

  if (RES == FLASH_RW_OK) {
    return true;
  } else {
    return false;
  }
}

/***************************************************/

// 字符串操作的函数
/**
 * 格式要求:
 * void xxx_t2string(xxx_t va, char*str);
 * xxx_t string2xxx_t(char*str);
 */
/***signed***/
void int32_t2string(const int32_t va, char *str) {
  (sign(va) < 0) ? sprintf(str, "-%d", abs(va)) : sprintf(str, "%d", abs(va));
}
int32_t string2int32_t(char *str) { return atoi(str); }
/***unsigned***/
void uint32_t2string(const uint32_t va, char *str) { sprintf(str, "%d", va); }
uint32_t string2uint32_t(char *str) {
  char *ptr;
  return strtoul(str, &ptr, 10);
}
/***float***/
void float2string(const float va, char *str) {
  int32_t head = (int32_t)va;
  int32_t point = (int32_t)((va - head) * 1000); // 三位小数
  (sign(va) < 0) ? sprintf(str, "-%d.%d", abs(head), abs(point))
                 : sprintf(str, "%d.%d", abs(head), abs(point));
}
float string2float(char *str) { return (float)atof(str); }

/***************************************************/

#define MAX_STARTUP_CNT 10 // 最大可容许的开机次数
// 由于uint32_t最多存42'9496'7296合43M的数,十个十位数就基本完全够用了
/**
 * @brief 日志系统配置数据结构体
 * @note name内存的字符应该与param一致
 */
#define log_str_t(param, value_len)                                            \
  struct {                                                                     \
    char name[sizeof(#param)];                                                 \
    char value[value_len];                                                     \
  } param
#define INIT_LOG_STR_NAME(param) .param.name = #param
/**
 * @brief 检测读取的字符中是否有对应参数
 */
#define DOES_INCLUDE(type, buffer, param)                                      \
  (strcmp(((type *)&buffer)->param.name, #param) == 0 ? true : false)
/**
 * @brief 对字符串里的变量进行简单的四则运算
 */
#define OPR_VAR_IN_STR(type_t, str, opr)                                       \
  do {                                                                         \
    type_t value = string2##type_t(str);                                       \
    value##opr;                                                                \
    type_t##2string(value, str);                                               \
  } while (0)

typedef struct {
  // 开机次数,只要完成一次开机并成功log_init完后那就会自增一
  log_str_t(startup_cnt, MAX_STARTUP_CNT + 1); // uint32_t
  // 其他
  log_str_t(other, 5); // float //测得图一乐
} log_cfg_t;

log_cfg_t log_cfg_r = {0};
log_cfg_t log_cfg_w = {
    INIT_LOG_STR_NAME(startup_cnt),
    INIT_LOG_STR_NAME(other),
};

///@brief 初始化log_cfg_w内的字符,不然全是'\0'了(
#define log_cfg_init                                                           \
  do {                                                                         \
    OPR_VAR_IN_STR(uint32_t, log_cfg_w.startup_cnt.value, = 0);                \
    OPR_VAR_IN_STR(uint32_t, log_cfg_w.other.value, = 0);                      \
  } while (0)

char *generate_a_new_filename(const log_cfg_t *p_log_cfg_w);
char *get_log_filename_of_this_run(void);

/***************************************************/

/**
 * @brief 将FATFS打开的文件数据在外部里备份一份先
 * @param FILE          一般为file
 * @param WRITE_BUFFER  一般为rw
 * @details 第一次FLASH_WT_BUF:给写入数据做备份
 *          第二次FLASH_WT_BUF:STORAGE_OVER_FLAG
 */
#define LOCAL_FILE_SYNC(FILE, WRITE_BUFFER, ...)                               \
  do {                                                                         \
    int8_t res;                                                                \
    FILE.LICENSE_CODE = FILE_VALID_LICENSE_CODE;                               \
    FILE.STORAGE_START_FLAG = FILE_FLAG_TRUE;                                  \
    FILE.STORAGE_OVER_FLAG = FILE_FLAG_FALSE;                                  \
    memcpy(&WRITE_BUFFER[0], &FILE, sizeof(FILE));                             \
    res = FLASH_WT_BUF((uint8_t *)rw, 0x0000, sizeof(rw));                     \
    LOG_PRINT_DEBUG("\tsync sol before user code is :%d\r\n", res);            \
    __VA_ARGS__;                                                               \
    ((file_t *)&WRITE_BUFFER)->STORAGE_START_FLAG = FILE_FLAG_FALSE;           \
    ((file_t *)&WRITE_BUFFER)->STORAGE_OVER_FLAG = FILE_FLAG_TRUE;             \
    res = FLASH_WT_BUF((uint8_t *)rw, 0x0000, sizeof(rw));                     \
    LOG_PRINT_DEBUG("\tsync sol after user code is :%d\r\n", res);             \
  } while (0)

/**
 * @brief  日志系统初始化
 * @return true 初始化成功
 * @return false 初始化失败
 * @bug    FATFS这个文件操作系统有蛮逆天的一点就是,
 *         如果板子掉电的时候文件还没同步完的话,那会导致整个FATFS格式的盘全寄了(内存没逝),
 *         包括且不限于：内存占用0字节看不到文件、看到文件但打不开(提示路径不存在)、打开文件但内文全是乱码
 * @remark 值得注意的是,FATFS是依靠f_close/f_sync,
 *         来将实际内部数据写入外置flash中的,
 *         实测也是,f_open与f_write的耗时很短,主要耗时都是在f_close/f_sync,
 *         上述bug的触发逻辑大概率是因为程序在调用log_write时突然掉电,导致写入硬盘的FATFS的配置文件不全,
 *         所以现在暂时采用的操作逻辑是:2s调用一次f_sync进行同步一次文件来,
 *         终于算是能用了,但还是有几率触发，也暂时没在网上找到更好的解决方案
 *         根据上述猜测的bug机理,未来可以试试在调用f_sync前
 *         先将file存进单片机内置的flash中, 然后再在init里手动f_sync一次
 */
bool log_init() {
  LOG_INIT_PRINTF("*** Loading FATFS ***\r\n");
  //< 文件系统挂载
  uint32_t timeOut = MAX_MKFS_CNT;
  FRESULT f_res;
  do {
    LOG_INIT_PRINTF("Trying to mount the system:%s\r\n", "0:/");
    f_res = f_mount(&FatFS, USERPath, 1);
    if (f_res != FR_OK) {
      LOG_INIT_PRINTF("Mount error, error code:%d\r\n", f_res);
      if (f_res == FR_NO_FILESYSTEM) {
        // 没有文件系统，需要格式化
        LOG_INIT_PRINTF("No file system, start formatting\r\n");
        // 创建fat卷
        // 这里根据版本不同函数输入参数不一样
        f_res = f_mkfs(USERPath, FM_FAT, 0, workspace, sizeof(workspace));
        // 若成功有文件系统后,再下次循环后会自动重新挂载
        LOG_INIT_PRINTF("Format Results:%d\r\n", f_res);
        if (f_res == FR_OK) {
          // 格式化成功,尝试重新挂载系统
          LOG_INIT_PRINTF(
              "Format successful, attempt to remount the system\r\n");
          f_res |= f_mount(NULL, USERPath, 1);
          f_res |= f_mount(&FatFS, USERPath, 1);
          // 重挂载结果
          LOG_INIT_PRINTF("Remount Results:%d\r\n", f_res);
        }
      }
      timeOut--;
    }
  } while (f_res != FR_OK && timeOut > 0);
  if (f_res == FR_OK) {
    // 文件系统挂载成功,格式化次数:%d次
    LOG_INIT_PRINTF("*** The file system was successfully mounted, with %d "
                    "formatting attempts ***\r\n",
                    MAX_MKFS_CNT - timeOut);
  } else {
    // 文件系统挂载失败,错误代码:%d
    LOG_INIT_PRINTF(
        "*** File system mounting failed with error code:%d ***\r\n", f_res);
    return false;
  }
  //< 文件系统挂载完毕
  //< 通过检查备份在缓冲区的数据,判断上次写入是否被打断
  FLASH_RD_BUF((uint8_t *)rw, 0x0000, sizeof(rw));
  LOG_INIT_PRINTF(
      "Check buffer data,read::LICENSE_CODE:%d,START_FLAG:%d,STOP_FLAG:%d\r\n",
      ((file_t *)&rw)->LICENSE_CODE,
      ((file_t *)&rw)->STORAGE_START_FLAG == FILE_FLAG_TRUE ? 1 : 0,
      ((file_t *)&rw)->STORAGE_OVER_FLAG == FILE_FLAG_TRUE ? 1 : 0);

  if (((file_t *)&rw)->LICENSE_CODE == FILE_VALID_LICENSE_CODE &&
      (((file_t *)&rw)->STORAGE_START_FLAG == FILE_FLAG_TRUE &&
       ((file_t *)&rw)->STORAGE_OVER_FLAG == FILE_FLAG_FALSE)) {
    LOG_INIT_PRINTF(
        "old file not successfully written,now try to write it again\r\n");
    file._ = ((file_t *)&rw)->_;
    if (f_sync(&file._) == FR_OK) {
      file.STORAGE_START_FLAG = FILE_FLAG_FALSE;
      file.STORAGE_OVER_FLAG = FILE_FLAG_TRUE;
      memcpy(&rw[0], &file, sizeof(file));
      FLASH_WT_BUF((uint8_t *)rw, 0x0000, sizeof(rw));
    }
    f_close(&file._);
  }

  //< 检查备份完成
  //< 查看配置文件信息以确定本次日志存储文件名
  LOG_INIT_PRINTF("*** Opening CFG file:\"%s\" ***\r\n", CONFIG_FILE_NAME);
  log_cfg_init; //

  f_res |=
      f_open(&file._, CONFIG_FILE_NAME, FA_WRITE | FA_READ | FA_OPEN_ALWAYS);
  if (f_res == FR_DENIED) {
    LOG_INIT_PRINTF("Open file denied\r\n");
    f_res = FR_OK;
    f_res |= f_open(&file._, CONFIG_FILE_NAME,
                    FA_WRITE | FA_READ | FA_OPEN_EXISTING);
  }
  LOG_INIT_PRINTF("Open file code:%d\r\n", f_res);
  //<< 读取配置信息
  f_res |= f_read(&file._, &rw, sizeof(log_cfg_t), &fnum);
  if (f_res == FR_OK) {
    memcpy(&log_cfg_r, rw, sizeof(log_cfg_t));
    if (DOES_INCLUDE(log_cfg_t, log_cfg_r, startup_cnt) == true) {
      // 成功读取到有效配置文件,则打印出内部的数据
      print("{log_init}Successfully read file, internal content is\"");
      for (uint8_t i = 0; i < sizeof(log_cfg_t); i++) {
        print("%c", rw[i]);
      }
      print("\"\r\n");
      // 开机数+1
      memcpy(&log_cfg_w, &log_cfg_r, sizeof(log_cfg_t));
      OPR_VAR_IN_STR(uint32_t, log_cfg_w.startup_cnt.value, ++);
    } else {
      // 未读到有效文件
      LOG_INIT_PRINTF(
          "No existed data in the file,next program would write the default "
          "data into file\r\n");
    }
  } else { // 开文件寄了
    LOG_INIT_PRINTF("Read file error,code: %d\r\n", f_res);
    LOCAL_FILE_SYNC(file, rw, f_close(&file._));
    return false;
  }

  f_res = FR_OK;
  f_res |= f_lseek(&file._, 0); // 把指针打回最开头重新复写数据
  LOG_INIT_PRINTF("CFG file lseek over\r\n");
  f_res |= f_write(&file._, &log_cfg_w, sizeof(log_cfg_t), &fnum);
  LOG_INIT_PRINTF("CFG file write over\r\n");
  LOCAL_FILE_SYNC(file, rw, f_res |= f_close(&file._));
  LOG_INIT_PRINTF("CFG file close over\r\n");

  //<< 完成配置文件的读取&写入
  if (f_res != FR_OK) {
    LOG_INIT_PRINTF("Write configuration file error:\"%d\r\n", f_res);
    return false;
  } else {
    // 根据配置信息来创建新的日志文件了
    char *name = generate_a_new_filename(&log_cfg_w);
    LOG_INIT_PRINTF("*** Create LOG file:\"%s\" ***\r\n", name);
    f_res |= f_open(&file._, name, FA_WRITE | FA_CREATE_ALWAYS);
    char StartUP[] = "ROBOMASTER,启动!\r\n";
    LOCAL_FILE_SYNC(file, rw,
                    f_res |= f_write(&file._, StartUP, sizeof(StartUP), &fnum));
    LOCAL_FILE_SYNC(file, rw, f_res |= f_sync(&file._));
    // f_res |= f_close(&file);
    /**
     * @note 长时间往一个文件内写数据的话最好使用f_sync
     *       能有效提升操作速度及稳定性
     * @ref https://www.armbbs.cn/forum.php?mod=viewthread&tid=91133
     */
    LOG_INIT_PRINTF("LOG file sync return code: %d\r\n", f_res);
    if (f_res == FR_OK) {
      return true;
    } else {
      return false;
    }
  }
}

/**
 * @brief 利用文件系统将数据填充至存储介质
 * @return true
 * @return false
 */
bool log_print(const uint8_t *pData, uint16_t len) {
  FRESULT f_res = FR_OK;

  f_res |= f_lseek(&file._, f_size(&file._)); // 把指针打回最尾部写数据//不耗时
  f_res |= f_write(&file._, pData, len, &fnum);

  static uint32_t last_sync_tick = 0;
  if (HAL_GetTick() - last_sync_tick < LOG_SYNC_DT) {
    return true;
  } else {
    LOG_PRINT_DEBUG("\r\n***file sync now...***\r\n");
    uint32_t tickstart = HAL_GetTick();
    LOCAL_FILE_SYNC(file, rw, f_res |= f_sync(&file._));
    // 单次写入512字节大概需要80ms
    print("f_sync spend time:%d ms\r\n", HAL_GetTick() - tickstart);
    last_sync_tick = HAL_GetTick();
  }

  if (f_res == FR_OK) {
    LOG_PRINT_DEBUG("Write LOG file successfully\r\n");
    return true;
  } else {
    LOG_PRINT_DEBUG("Write LOG file fail\r\n");
    return false;
  }
  //}
}

#define __NEW_FILENAME_PREFIX "log_\0" // 前缀
#define __NEW_FILENAME_SUFFIX ".dat\0" // 后缀
#define LEN_OF_NFNP sizeof(__NEW_FILENAME_PREFIX)
#define LEN_OF_NFNS sizeof(__NEW_FILENAME_SUFFIX)
/**
 * @brief 创建此次运行存储日志文件名
 *        格式:log_(运行次数).dat
 */
char log_filename_of_this_run[LEN_OF_NFNP + MAX_STARTUP_CNT + 1 + LEN_OF_NFNS] =
    {__NEW_FILENAME_PREFIX};
char *generate_a_new_filename(const log_cfg_t *p_log_cfg_w) {
  strcat(log_filename_of_this_run, p_log_cfg_w->startup_cnt.value);
  strcat(log_filename_of_this_run, __NEW_FILENAME_SUFFIX);
  return &log_filename_of_this_run[0];
}

char *get_log_filename_of_this_run(void) {
  return &log_filename_of_this_run[0];
}