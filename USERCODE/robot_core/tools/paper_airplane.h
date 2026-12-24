#ifndef PAPER_AIRPLANE_H
#define PAPER_AIRPLANE_H
// #include "main.h"
#include "stdbool.h"
#include "usart.h"

#ifdef __cplusplus
extern "C" {
#endif
#define host_uart huart10

/**
 * @note 日志规范:
 *  SYS->系统重大事件更新,数据量一般比较少但十分重要,别拿这玩意乱塞东西
 *  WARN->警告
 *  ERR->报错
 *  INFO->日常刷新
 */

//
void _pap_plot(const char *prefix, uint8_t num_args, ...);
void _pap_text(const char *prefix, const char *string);
void append_to_buffer(const char *fmt, ...);

/**
 * @brief 添加英文文本(打中文在上位机分窗后不显示)
 * @note 句子结尾记得加"\n"!!!
 */
#define pap_text(prefix, ...) append_to_buffer("{" #prefix "}", __VA_ARGS__)
#define pap_text2(prefix, ...) print("{" #prefix "}", __VA_ARGS__)
/**
 * @brief 添加绘图
 * @remark 为啥要专门整个宏?主要还是为了偷懒可以少打对双引号(
 */
#define pap_plot(prefix, num_args, ...)                                        \
  _pap_plot(#prefix, num_args, __VA_ARGS__);

bool is_pap_free(void);
void force_clear_pap_buffer(void);
void show_data_to_pap(void);

#ifdef __cplusplus
}
#endif

#endif
