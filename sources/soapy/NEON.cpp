#include "MipiDevice.hpp"
#include <SoapySDR/Logger.hpp>
#include <SoapySDR/Formats.hpp>
#include <SoapySDR/Types.hpp>
#include <fcntl.h>
#include <poll.h>
#include <unistd.h>
#include <sys/mman.h>
#include <sys/ioctl.h>
#include <cerrno>
#include <cstring>
#include <algorithm>
#include <cmath>
#include <limits>
#include <atomic>

// ---------- RX NEON Helpers ----------

// 1 Channel: Convert contiguous CS8 to CF32
void MipiDevice::convert_CS8_to_CF32_NEON(const int8_t *input, float *output, size_t count)
{
    size_t i = 0;
#if defined(__ARM_NEON)
    float32x4_t vscale = vdupq_n_f32(1.0f / 127.0f);

    for (; i + 8 <= count; i += 8) {
        int8x16_t in_s8 = vld1q_s8(input + 2 * i);

        int16x8_t in_s16_lo = vmovl_s8(vget_low_s8(in_s8));
        int16x8_t in_s16_hi = vmovl_s8(vget_high_s8(in_s8));

        int32x4_t in_s32_0 = vmovl_s16(vget_low_s16(in_s16_lo));
        int32x4_t in_s32_1 = vmovl_s16(vget_high_s16(in_s16_lo));
        int32x4_t in_s32_2 = vmovl_s16(vget_low_s16(in_s16_hi));
        int32x4_t in_s32_3 = vmovl_s16(vget_high_s16(in_s16_hi));

        float32x4_t f32_0 = vmulq_f32(vcvtq_f32_s32(in_s32_0), vscale);
        float32x4_t f32_1 = vmulq_f32(vcvtq_f32_s32(in_s32_1), vscale);
        float32x4_t f32_2 = vmulq_f32(vcvtq_f32_s32(in_s32_2), vscale);
        float32x4_t f32_3 = vmulq_f32(vcvtq_f32_s32(in_s32_3), vscale);

        vst1q_f32(output + 2 * i,      f32_0);
        vst1q_f32(output + 2 * i + 4,  f32_1);
        vst1q_f32(output + 2 * i + 8,  f32_2);
        vst1q_f32(output + 2 * i + 12, f32_3);
    }
#endif
    for (; i < count; ++i) {
        output[2*i+0] = float(input[2*i+0]) / 127.0f;
        output[2*i+1] = float(input[2*i+1]) / 127.0f;
    }
}

// 4 Channel: Deinterleave CS8 -> CS8
// Input: I0 Q0 I1 Q1 I2 Q2 I3 Q3 ...
void MipiDevice::deinterleave_CS8_NEON(const int8_t *input, void * const *buffs, size_t numElems)
{
    int8_t* d0 = buffs ? (int8_t*)buffs[0] : nullptr;
    int8_t* d1 = buffs ? (int8_t*)buffs[1] : nullptr;
    int8_t* d2 = buffs ? (int8_t*)buffs[2] : nullptr;
    int8_t* d3 = buffs ? (int8_t*)buffs[3] : nullptr;
    
    size_t i = 0;
#if defined(__ARM_NEON)
    const int16_t* src16 = (const int16_t*)input; // Treat IQ pair as one int16 element
    int16_t* d0_16 = (int16_t*)d0;
    int16_t* d1_16 = (int16_t*)d1;
    int16_t* d2_16 = (int16_t*)d2;
    int16_t* d3_16 = (int16_t*)d3;

    // Process 8 elements per channel per loop (32 elements total read)
    for (; i + 8 <= numElems; i += 8) {
        // Load 4 interleaved vectors of 8 x int16 (I+Q)
        // lane 0 = ch0, lane 1 = ch1, etc.
        int16x8x4_t v = vld4q_s16(src16);
        src16 += 32; 

        if (d0_16) { vst1q_s16(d0_16, v.val[0]); d0_16 += 8; }
        if (d1_16) { vst1q_s16(d1_16, v.val[1]); d1_16 += 8; }
        if (d2_16) { vst1q_s16(d2_16, v.val[2]); d2_16 += 8; }
        if (d3_16) { vst1q_s16(d3_16, v.val[3]); d3_16 += 8; }
    }
    const int8_t* rem_src = (const int8_t*)src16;
#else
    const int8_t* rem_src = input;
#endif
    
    // Fallback for remaining samples
    for (; i < numElems; ++i) {
        // each step reads 4 channels * 2 bytes = 8 bytes
        if (d0) { d0[2*i] = rem_src[0]; d0[2*i+1] = rem_src[1]; }
        if (d1) { d1[2*i] = rem_src[2]; d1[2*i+1] = rem_src[3]; }
        if (d2) { d2[2*i] = rem_src[4]; d2[2*i+1] = rem_src[5]; }
        if (d3) { d3[2*i] = rem_src[6]; d3[2*i+1] = rem_src[7]; }
        rem_src += 8;
    }
}

// 4 Channel: Deinterleave CS8 -> CF32
void MipiDevice::deinterleave_CS8_to_CF32_NEON(const int8_t *input, void * const *buffs, size_t numElems)
{
    float* f0 = buffs ? (float*)buffs[0] : nullptr;
    float* f1 = buffs ? (float*)buffs[1] : nullptr;
    float* f2 = buffs ? (float*)buffs[2] : nullptr;
    float* f3 = buffs ? (float*)buffs[3] : nullptr;
    
    size_t i = 0;
#if defined(__ARM_NEON)
    const int16_t* src16 = (const int16_t*)input;
    float32x4_t vscale = vdupq_n_f32(1.0f / 127.0f);

    for (; i + 8 <= numElems; i += 8) {
        // 1. Load interleaved IQ pairs
        int16x8x4_t v = vld4q_s16(src16);
        src16 += 32;

        // Helper to expand int16x8 (8 packed IQ pairs) to 16 floats
        auto expand_and_store = [&](int16x8_t packed_iq, float* dst) {
            int8x16_t s8 = vreinterpretq_s8_s16(packed_iq);
            
            // Expand low 8 int8s -> 8 floats
            int16x8_t s16_lo = vmovl_s8(vget_low_s8(s8));
            int32x4_t s32_0  = vmovl_s16(vget_low_s16(s16_lo));
            int32x4_t s32_1  = vmovl_s16(vget_high_s16(s16_lo));
            
            // Expand high 8 int8s -> 8 floats
            int16x8_t s16_hi = vmovl_s8(vget_high_s8(s8));
            int32x4_t s32_2  = vmovl_s16(vget_low_s16(s16_hi));
            int32x4_t s32_3  = vmovl_s16(vget_high_s16(s16_hi));
            
            // Convert and scale
            vst1q_f32(dst,    vmulq_f32(vcvtq_f32_s32(s32_0), vscale));
            vst1q_f32(dst+4,  vmulq_f32(vcvtq_f32_s32(s32_1), vscale));
            vst1q_f32(dst+8,  vmulq_f32(vcvtq_f32_s32(s32_2), vscale));
            vst1q_f32(dst+12, vmulq_f32(vcvtq_f32_s32(s32_3), vscale));
        };

        if (f0) expand_and_store(v.val[0], f0 + 2*i);
        if (f1) expand_and_store(v.val[1], f1 + 2*i);
        if (f2) expand_and_store(v.val[2], f2 + 2*i);
        if (f3) expand_and_store(v.val[3], f3 + 2*i);
    }
    const int8_t* rem_src = (const int8_t*)src16;
#else
    const int8_t* rem_src = input;
#endif
    
    // Fallback
    for (; i < numElems; ++i) {
        if (f0) { f0[2*i] = float(rem_src[0])/127.0f; f0[2*i+1] = float(rem_src[1])/127.0f; }
        if (f1) { f1[2*i] = float(rem_src[2])/127.0f; f1[2*i+1] = float(rem_src[3])/127.0f; }
        if (f2) { f2[2*i] = float(rem_src[4])/127.0f; f2[2*i+1] = float(rem_src[5])/127.0f; }
        if (f3) { f3[2*i] = float(rem_src[6])/127.0f; f3[2*i+1] = float(rem_src[7])/127.0f; }
        rem_src += 8;
    }
}

// ---------- Tx NEON Functions ----------
void MipiDevice::convert_CF32_to_CS8_NEON(const float *input, int8_t *output, size_t count)
{
    size_t i = 0;
    
#if defined(__ARM_NEON)
    // Scale factor: 127.0 to utilize full range -127 to 127
    float32x4_t vscale = vdupq_n_f32(127.0f); 

    for (; i + 8 <= count; i += 8) {
        float32x4_t in0 = vld1q_f32(input + 2*i);      
        float32x4_t in1 = vld1q_f32(input + 2*i + 4);  
        float32x4_t in2 = vld1q_f32(input + 2*i + 8);  
        float32x4_t in3 = vld1q_f32(input + 2*i + 12); 

        in0 = vmulq_f32(in0, vscale);
        in1 = vmulq_f32(in1, vscale);
        in2 = vmulq_f32(in2, vscale);
        in3 = vmulq_f32(in3, vscale);

        int32x4_t int0 = vcvtq_s32_f32(in0);
        int32x4_t int1 = vcvtq_s32_f32(in1);
        int32x4_t int2 = vcvtq_s32_f32(in2);
        int32x4_t int3 = vcvtq_s32_f32(in3);

        int16x8_t packed_16_0 = vcombine_s16(vqmovn_s32(int0), vqmovn_s32(int1));
        int16x8_t packed_16_1 = vcombine_s16(vqmovn_s32(int2), vqmovn_s32(int3));

        int8x8_t result0 = vqmovn_s16(packed_16_0);
        int8x8_t result1 = vqmovn_s16(packed_16_1);

        vst1_s8(output + 2*i, result0);
        vst1_s8(output + 2*i + 8, result1);
    }
#endif

    for (; i < count; ++i) {
        output[2*i]     = (int8_t)(std::max(-128.0f, std::min(127.0f, input[2*i] * 127.0f)));     
        output[2*i + 1] = (int8_t)(std::max(-128.0f, std::min(127.0f, input[2*i + 1] * 127.0f))); 
    }
}

void MipiDevice::interleave_CS8_NEON(const void * const *hwBuffs, int8_t *output, size_t numElems)
{
    const int8_t *s0 = hwBuffs ? static_cast<const int8_t*>(hwBuffs[0]) : nullptr;
    const int8_t *s1 = hwBuffs ? static_cast<const int8_t*>(hwBuffs[1]) : nullptr;
    const int8_t *s2 = hwBuffs ? static_cast<const int8_t*>(hwBuffs[2]) : nullptr;
    const int8_t *s3 = hwBuffs ? static_cast<const int8_t*>(hwBuffs[3]) : nullptr;

    size_t i = 0;
#if defined(__ARM_NEON)
    const int16_t *s0_16 = reinterpret_cast<const int16_t*>(s0);
    const int16_t *s1_16 = reinterpret_cast<const int16_t*>(s1);
    const int16_t *s2_16 = reinterpret_cast<const int16_t*>(s2);
    const int16_t *s3_16 = reinterpret_cast<const int16_t*>(s3);
    int16_t *dst16 = reinterpret_cast<int16_t*>(output);
    const int16x8_t vzero = vdupq_n_s16(0);

    for (; i + 8 <= numElems; i += 8) {
        int16x8x4_t v;
        v.val[0] = s0_16 ? vld1q_s16(s0_16) : vzero;
        v.val[1] = s1_16 ? vld1q_s16(s1_16) : vzero;
        v.val[2] = s2_16 ? vld1q_s16(s2_16) : vzero;
        v.val[3] = s3_16 ? vld1q_s16(s3_16) : vzero;
        vst4q_s16(dst16, v);
        if (s0_16) s0_16 += 8;
        if (s1_16) s1_16 += 8;
        if (s2_16) s2_16 += 8;
        if (s3_16) s3_16 += 8;
        dst16 += 32;
    }
#endif
    for (; i < numElems; ++i) {
        int8_t *d = output + i * 8;
        d[0] = s0 ? s0[2*i] : 0; d[1] = s0 ? s0[2*i+1] : 0;
        d[2] = s1 ? s1[2*i] : 0; d[3] = s1 ? s1[2*i+1] : 0;
        d[4] = s2 ? s2[2*i] : 0; d[5] = s2 ? s2[2*i+1] : 0;
        d[6] = s3 ? s3[2*i] : 0; d[7] = s3 ? s3[2*i+1] : 0;
    }
}

void MipiDevice::interleave_CF32_to_CS8_NEON(const void * const *hwBuffs, int8_t *output, size_t numElems)
{
    const float *f0 = hwBuffs ? static_cast<const float*>(hwBuffs[0]) : nullptr;
    const float *f1 = hwBuffs ? static_cast<const float*>(hwBuffs[1]) : nullptr;
    const float *f2 = hwBuffs ? static_cast<const float*>(hwBuffs[2]) : nullptr;
    const float *f3 = hwBuffs ? static_cast<const float*>(hwBuffs[3]) : nullptr;

    size_t i = 0;
#if defined(__ARM_NEON)
    const float32x4_t vscale = vdupq_n_f32(127.0f);
    const int16x8_t vzero = vdupq_n_s16(0);
    int16_t *dst16 = reinterpret_cast<int16_t*>(output);

    auto load_cvt = [&](const float *fp, size_t idx) -> int16x8_t {
        if (!fp) return vzero;
        float32x4_t p0 = vmulq_f32(vld1q_f32(fp + 2*idx),      vscale);
        float32x4_t p1 = vmulq_f32(vld1q_f32(fp + 2*idx + 4),  vscale);
        float32x4_t p2 = vmulq_f32(vld1q_f32(fp + 2*idx + 8),  vscale);
        float32x4_t p3 = vmulq_f32(vld1q_f32(fp + 2*idx + 12), vscale);
        int16x8_t q0 = vcombine_s16(vqmovn_s32(vcvtq_s32_f32(p0)), vqmovn_s32(vcvtq_s32_f32(p1)));
        int16x8_t q1 = vcombine_s16(vqmovn_s32(vcvtq_s32_f32(p2)), vqmovn_s32(vcvtq_s32_f32(p3)));
        int8x16_t b = vcombine_s8(vqmovn_s16(q0), vqmovn_s16(q1));
        return vreinterpretq_s16_s8(b);
    };

    for (; i + 8 <= numElems; i += 8) {
        int16x8x4_t v;
        v.val[0] = load_cvt(f0, i);
        v.val[1] = load_cvt(f1, i);
        v.val[2] = load_cvt(f2, i);
        v.val[3] = load_cvt(f3, i);
        vst4q_s16(dst16, v);
        dst16 += 32;
    }
#endif
    auto cvt1 = [](float x) -> int8_t {
        return static_cast<int8_t>(std::max(-128.0f, std::min(127.0f, x * 127.0f)));
    };
    for (; i < numElems; ++i) {
        int8_t *d = output + i * 8;
        d[0] = f0 ? cvt1(f0[2*i]) : 0; d[1] = f0 ? cvt1(f0[2*i+1]) : 0;
        d[2] = f1 ? cvt1(f1[2*i]) : 0; d[3] = f1 ? cvt1(f1[2*i+1]) : 0;
        d[4] = f2 ? cvt1(f2[2*i]) : 0; d[5] = f2 ? cvt1(f2[2*i+1]) : 0;
        d[6] = f3 ? cvt1(f3[2*i]) : 0; d[7] = f3 ? cvt1(f3[2*i+1]) : 0;
    }
}
