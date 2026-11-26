/**
  ******************************************************************************
  * @file    err.c
  * @brief   统一错误码转字符串
  ******************************************************************************
  */

#include "err.h"

const char *ErrStr(ErrCode e)
{
    switch (e) {
    case ERR_OK:          return "OK";
    case ERR_PARAM:       return "PARAM";
    case ERR_STATE:       return "STATE";
    case ERR_TIMEOUT:     return "TIMEOUT";
    case ERR_NODEV:       return "NODEV";
    case ERR_IO:          return "IO";
    case ERR_CHECKSUM:    return "CHECKSUM";
    case ERR_FULL:        return "FULL";
    case ERR_UNSUPPORTED: return "UNSUPPORTED";
    default:              return "UNKNOWN";
    }
}
