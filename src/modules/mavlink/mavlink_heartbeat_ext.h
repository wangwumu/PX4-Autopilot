/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

/**
 * @file mavlink_heartbeat_ext.h
 *
 * 加密心跳扩展基础状态（EXT）——协议见 docs/docs/61129.0/加密心跳扩展基础状态.md。
 *
 * 建链后的加密心跳明文 = deviceID(4B) || HEARTBEAT(9B) || EXT(84B, 小端)。
 * 明文待命心跳保持 9B 不变。
 *
 * fill():  从 uORB 聚合基础状态（位置/速度/姿态/GPS/电池/模式 + 相对高度/空速/VTOL
 *          阶段/起降/电流/温度/异常/飞控时间戳 + GPS UTC/健康位/CPU 负载/GNSS 状态/
 *          振动等级 + 保留区 v1 的推力指令）序列化为 EXT。
 * parse(): 将 EXT 解析为可读文本（供联调日志显示），按 37/55/63/72/84 分段。
 *
 * 保留区 v1（offset 72–83，2026-11-28 启用）：reserved[0] = 1（版本号），
 * reserved[1] = 推力指令百分比（`vehicle_thrust_setpoint` 模值 × 100，0–100，255 = 未知），
 * reserved[2..11] 仍全 0。帧长不变（84B）⇒ 旧接收方按 reserved[0]==0 判「未启用」，忽略即可。
 * 接收方（QGC）据此填 VFR_HUD.throttle ⇒ OpsView/RomView 状态栏的「推力」。
 *
 * 兼容性：接收方会收到 37B（60822）/ 55B（60824）/ 84B（60825）三种帧。本端固定发
 * 84B；parse() 仍能显示旧帧已经包含的段。
 */
#pragma once

#include <stdint.h>
#include <stddef.h>

namespace MavlinkHeartbeatExt
{
/** EXT 固定长度：84 字节（协议见 61013.0 §4.1 字段表）。 */
constexpr uint32_t kExtLen = 84;

/**
 * 从 uORB 聚合基础状态并序列化为 EXT（小端，kExtLen 字节）。
 * out_len < kExtLen 时不写入，返回 false。
 */
bool fill(uint8_t *out, uint32_t out_len);

/**
 * 解析 EXT 为可读文本。按长度分段显示：≥37 基础段、≥55 60824 段、
 * ≥63 gps_utc、≥72 系统状态段、≥84 保留区版本号。
 * len < 37 时输出 "(EXT 短 %u)"。
 */
void parse(const uint8_t *ext, uint32_t len, char *out, size_t out_len);
}
