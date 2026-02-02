/*
 * app_lora_aloha.h
 * Pure ALOHA协议接口定义
 */

#ifndef _APP_LORA_ALOHA_H_
#define _APP_LORA_ALOHA_H_

#include <stdint.h>

/**
 * @brief ALOHA协议线程入口
 * @param parameter 线程参数（未使用）
 */
void lora_aloha_thread_entry(void *parameter);

/**
 * @brief 发送ALOHA入网请求
 */
void Send_Join_Request_ALOHA(void);

/**
 * @brief ALOHA模式发送数据
 */
void aloha_send_data(void);

#endif /* _APP_LORA_ALOHA_H_ */
