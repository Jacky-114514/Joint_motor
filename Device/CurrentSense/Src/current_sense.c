#include "current_sense.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

static current_sense_config_t configuration;
static float offset[3];
static float mean[3];
static float squared_deviation[3];
static float amperes_per_count[3];
static uint32_t sample_count;
static uint32_t last_sequence;
static bool initialized;
static bool calibrating;
static bool calibrated;

jm_status_t CurrentSense_Init(const current_sense_config_t *config)
{
    initialized = false;
    calibrated = false;
    calibrating = false;
    if (config == NULL || !isfinite(config->adc_reference_v)
        || config->adc_reference_v <= 0.0f || config->adc_full_scale_count < 2U
        || config->adc_full_scale_count > UINT32_C(16777216)
        || config->offset_sample_count < 2U || config->offset_sample_count > 65536U
        || !isfinite(config->max_offset_stddev_counts) || config->max_offset_stddev_counts < 0.0f
        || !isfinite(config->max_offset_stddev_counts * config->max_offset_stddev_counts)
        || !isfinite(config->offset_min_counts) || !isfinite(config->offset_max_counts)
        || config->offset_min_counts < 0.0f
        || config->offset_max_counts >= (float)config->adc_full_scale_count
        || config->offset_min_counts >= config->offset_max_counts) {
        return JM_INVALID_ARGUMENT;
    }
    for (unsigned int i = 0; i < 3U; ++i) {
        if (!isfinite(config->shunt_ohm[i]) || config->shunt_ohm[i] <= 0.0f
            || !isfinite(config->amplifier_gain[i]) || config->amplifier_gain[i] <= 0.0f
            || (config->current_sign[i] != 1 && config->current_sign[i] != -1)) {
            return JM_INVALID_ARGUMENT;
        }
        amperes_per_count[i] = (float)config->current_sign[i] * config->adc_reference_v
            / (float)config->adc_full_scale_count
            / config->shunt_ohm[i] / config->amplifier_gain[i];
        if (!isfinite(amperes_per_count[i]) || amperes_per_count[i] == 0.0f) {
            return JM_INVALID_ARGUMENT;
        }
    }
    configuration = *config;
    initialized = true;
    return JM_OK;
}

jm_status_t CurrentSense_BeginCalibration(void)
{
    if (!initialized) {
        return JM_NOT_READY;
    }
    calibrated = false;
    calibrating = true;
    sample_count = 0U;
    memset(mean, 0, sizeof(mean));
    memset(squared_deviation, 0, sizeof(squared_deviation));
    return JM_OK;
}

jm_status_t CurrentSense_PushCalibration(const bsp_adc_frame_t *frame)
{
    if (!initialized || !calibrating) {
        return JM_NOT_READY;
    }
    if (frame == NULL || frame->completed_mask != MOTOR_PHASE_ALL_MASK || frame->error_flags != 0U) {
        calibrating = false;
        return JM_IO_ERROR;
    }
    if (sample_count != 0U && frame->stamp.sequence != last_sequence + 1U) {
        calibrating = false;
        return JM_STALE;
    }
    for (unsigned int i = 0; i < 3U; ++i) {
        if (frame->raw[i] >= configuration.adc_full_scale_count) {
            calibrating = false;
            return JM_IO_ERROR;
        }
    }
    ++sample_count;
    last_sequence = frame->stamp.sequence;
    /* Welford 递推均值和方差，不保留整段样本，避免大数组和平方和消减误差。 */
    for (unsigned int i = 0; i < 3U; ++i) {
        const float value = (float)frame->raw[i];
        const float delta = value - mean[i];
        mean[i] += delta / (float)sample_count;
        squared_deviation[i] += delta * (value - mean[i]);
    }
    if (sample_count < configuration.offset_sample_count) {
        return JM_NOT_READY;
    }
    calibrating = false;
    const float variance_limit = configuration.max_offset_stddev_counts
        * configuration.max_offset_stddev_counts;
    for (unsigned int i = 0; i < 3U; ++i) {
        const float variance = squared_deviation[i] / (float)(sample_count - 1U);
        if (!isfinite(mean[i]) || !isfinite(variance) || variance > variance_limit
            || mean[i] < configuration.offset_min_counts || mean[i] > configuration.offset_max_counts) {
            return JM_FAULT;
        }
    }
    memcpy(offset, mean, sizeof(offset));
    calibrated = true;
    return JM_OK;
}

bool CurrentSense_IsCalibrated(void)
{
    return initialized && calibrated;
}

void CurrentSense_InvalidateCalibration(void)
{
    calibrated = false;
    calibrating = false;
}

jm_status_t CurrentSense_Convert(const bsp_adc_frame_t *frame, current_sample_t *sample)
{
    if (sample == NULL || frame == NULL) {
        return JM_INVALID_ARGUMENT;
    }
    sample->stamp = frame->stamp;
    sample->amperes = (phase_abc_t){0};
    sample->valid_mask = 0U;
    sample->reconstructed_mask = 0U;
    sample->calibrated = initialized && calibrated;
    if (!sample->calibrated) {
        return JM_NOT_READY;
    }
    if (frame->completed_mask != MOTOR_PHASE_ALL_MASK || frame->error_flags != 0U) {
        return JM_IO_ERROR;
    }
    float current[3];
    for (unsigned int i = 0; i < 3U; ++i) {
        if (frame->raw[i] >= configuration.adc_full_scale_count) {
            return JM_IO_ERROR;
        }
        current[i] = ((float)frame->raw[i] - offset[i]) * amperes_per_count[i];
        if (!isfinite(current[i])) {
            return JM_IO_ERROR;
        }
    }
    sample->amperes = (phase_abc_t){current[0], current[1], current[2]};
    sample->valid_mask = frame->window_valid_mask & MOTOR_PHASE_ALL_MASK;
    return sample->valid_mask == MOTOR_PHASE_ALL_MASK ? JM_OK : JM_NOT_READY;
}
