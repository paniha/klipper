// Second Order sections Filter implementation using Fixed Point math
//
// Copyright (C) 2025  Gareth Farrington <gareth@waves.ky>
//
// This file may be distributed under the terms of the GNU GPLv3 license.

#include "basecmd.h" // oid_alloc
#include "command.h" // DECL_COMMAND
#include "sched.h" // shutdown
#include "sos_filter.h" // sos_filter

// filter strucutre sizes
#define SECTION_WIDTH 5
#define STATE_WIDTH 2

struct sos_filter_section {
    // filter composed of second order sections
    int32_t coeff[SECTION_WIDTH]; // aka sos
    int32_t state[STATE_WIDTH];   // aka zi
};

struct sos_filter {
    uint8_t max_sections, n_sections, coeff_frac_bits, scale_frac_bits;
    uint8_t auto_offset;
    int32_t offset, scale;
    // filter composed of second order sections
    struct sos_filter_section filter[0];
};

static inline int
overflows_int32(int64_t value)
{
    return value > (int64_t)INT32_MAX || value < (int64_t)INT32_MIN;
}

// Multiply a coeff*value and shift result by coeff_frac_bits
static int
fixed_mul(int32_t coeff, int32_t value, uint_fast8_t frac_bits, int32_t *res)
{
    // This optimizes to single cycle SMULL on Arm Coretex M0+
    int64_t result = (int64_t)coeff * (int64_t)value;
    if (frac_bits) {
        // round up at the last bit to be shifted away
        result += 1LL << (frac_bits - 1);
        // shift the decimal right to discard the coefficient fractional bits
        result >>= frac_bits;
    }
    // truncate significant 32 bits
    *res = (int32_t)result;
    // check for overflow of int32_t
    if (overflows_int32(result))
        return -1;
    return 0;
}

// Apply the sosfilt algorithm to a new datapoint
int
sos_filter_apply(struct sos_filter *sf, int32_t *pvalue)
{
    int32_t raw_val = *pvalue;

    // Automatically apply offset (if requested)
    if (sf->auto_offset) {
        sf->offset = -raw_val;
        sf->auto_offset = 0;
    }

    // Apply offset and scale.  Sums are calculated in 64bit so that
    // overflows can be detected without relying on signed wraparound.
    int64_t offset_val = (int64_t)raw_val + sf->offset;
    if (overflows_int32(offset_val))
        return -1;
    int32_t cur_val;
    int ret = fixed_mul(sf->scale, (int32_t)offset_val, sf->scale_frac_bits,
                        &cur_val);
    if (ret)
        return -1;

    // foreach section
    uint_fast8_t cfb = sf->coeff_frac_bits;
    for (int section_idx = 0; section_idx < sf->n_sections; section_idx++) {
        struct sos_filter_section *section = &(sf->filter[section_idx]);
        // apply the section's filter coefficients to input
        int32_t c0_cur, next_val, c1_cur, c2_cur, c3_next, c4_next;
        int ret = fixed_mul(section->coeff[0], cur_val, cfb, &c0_cur);
        int64_t next_val64 = (int64_t)c0_cur + section->state[0];
        if (ret || overflows_int32(next_val64))
            // Overflow
            return -1;
        next_val = next_val64;
        ret = fixed_mul(section->coeff[1], cur_val, cfb, &c1_cur);
        ret |= fixed_mul(section->coeff[3], next_val, cfb, &c3_next);
        ret |= fixed_mul(section->coeff[2], cur_val, cfb, &c2_cur);
        ret |= fixed_mul(section->coeff[4], next_val, cfb, &c4_next);
        int64_t state0 = (int64_t)c1_cur - c3_next + section->state[1];
        int64_t state1 = (int64_t)c2_cur - c4_next;
        if (ret || overflows_int32(state0) || overflows_int32(state1))
            // Overflow
            return -1;
        section->state[0] = state0;
        section->state[1] = state1;
        cur_val = next_val;
    }

    *pvalue = cur_val;
    return 0;
}

// Create an sos_filter
void
command_config_sos_filter(uint32_t *args)
{
    uint8_t max_sections = args[1];
    uint32_t size = offsetof(struct sos_filter, filter[max_sections]);
    struct sos_filter *sf = oid_alloc(args[0]
                            , command_config_sos_filter, size);
    sf->max_sections = max_sections;
}
DECL_COMMAND(command_config_sos_filter, "config_sos_filter oid=%c"
    " max_sections=%c");

// Lookup an sos_filter
struct sos_filter *
sos_filter_oid_lookup(uint8_t oid)
{
    return oid_lookup(oid, command_config_sos_filter);
}

// Check that a section index parameter is valid
static void
validate_section_index(struct sos_filter *sf, uint8_t section_idx)
{
    if (section_idx >= sf->max_sections)
        shutdown("Filter section index larger than max_sections");
}

// Set one section of the filter
void
command_sos_filter_set_section(uint32_t *args)
{
    struct sos_filter *sf = sos_filter_oid_lookup(args[0]);
    // setting a section marks the filter as inactive
    sf->n_sections = 0;
    uint8_t section_idx = args[1];
    validate_section_index(sf, section_idx);
    // copy section data
    uint8_t arg_base = 2;
    for (uint8_t i = 0; i < SECTION_WIDTH; i++) {
        sf->filter[section_idx].coeff[i] = args[i + arg_base];
    }
}
DECL_COMMAND(command_sos_filter_set_section
    , "sos_filter_set_section oid=%c section_idx=%c"
    " sos0=%i sos1=%i sos2=%i sos3=%i sos4=%i");

// Set the state of one section of the filter
void
command_sos_filter_set_state(uint32_t *args)
{
    struct sos_filter *sf = sos_filter_oid_lookup(args[0]);
    // setting a section's state marks the filter as inactive
    sf->n_sections = 0;
    // copy state data
    uint8_t section_idx = args[1];
    validate_section_index(sf, section_idx);
    uint8_t arg_base = 2;
    sf->filter[section_idx].state[0] = args[0 + arg_base];
    sf->filter[section_idx].state[1] = args[1 + arg_base];
}
DECL_COMMAND(command_sos_filter_set_state
    , "sos_filter_set_state oid=%c section_idx=%c state0=%i state1=%i");

// Set incoming sample offset/scaling
void
command_trigger_analog_set_offset_scale(uint32_t *args)
{
    struct sos_filter *sf = sos_filter_oid_lookup(args[0]);
    sf->offset = args[1];
    sf->scale = args[2];
    sf->scale_frac_bits = args[3] & 0x3f;
    sf->auto_offset = args[4];
}
DECL_COMMAND(command_trigger_analog_set_offset_scale,
    "sos_filter_set_offset_scale oid=%c offset=%i scale=%i scale_frac_bits=%c"
    " auto_offset=%c");

// Set one section of the filter
void
command_sos_filter_activate(uint32_t *args)
{
    struct sos_filter *sf = sos_filter_oid_lookup(args[0]);
    uint8_t n_sections = args[1];
    if (n_sections > sf->max_sections)
        shutdown("Filter section index larger than max_sections");
    sf->n_sections = n_sections;
    sf->coeff_frac_bits = args[2] & 0x3f;
}
DECL_COMMAND(command_sos_filter_activate
    , "sos_filter_set_active oid=%c n_sections=%c coeff_frac_bits=%c");
