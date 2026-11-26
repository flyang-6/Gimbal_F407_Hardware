/**
  ******************************************************************************
  * @file    err.h
  * @brief   统一错误码 —— 任务一要求 4:"初始化失败、通信超时、数据校验失败
  *          必须有明确返回值, 不允许静默失败"
  *
  * 用法:
  *     ErrCode e = BspI2c_ReadReg(addr, reg, &v);
  *     if (e != ERR_OK) { LOG_E("read reg 0x%02X: %s", reg, ErrStr(e)); }
  ******************************************************************************
  */
#ifndef ERR_H
#define ERR_H

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    ERR_OK = 0,          /* 成功 */

    ERR_PARAM,           /* 参数非法(越界、空指针、长度不对) */
    ERR_STATE,           /* 状态不允许(未初始化、正忙、模式不对) */
    ERR_TIMEOUT,         /* 超时(通信无响应) */
    ERR_NODEV,           /* 设备不存在(地址无应答) */
    ERR_IO,              /* 总线/硬件错误 */
    ERR_CHECKSUM,        /* 数据校验失败 */
    ERR_FULL,            /* 缓冲满(数据被丢弃) */
    ERR_UNSUPPORTED,     /* 不支持的操作 */

    ERR_COUNT            /* 仅用于统计, 不是错误 */
} ErrCode;

/** 错误码转字符串, 用于日志。 */
const char *ErrStr(ErrCode e);

#ifdef __cplusplus
}
#endif

#endif /* ERR_H */
