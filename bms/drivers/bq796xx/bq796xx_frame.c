#include "bq796xx_frame.h"

#include <string.h>

uint16_t bq796xx_crc16(const uint8_t *data, size_t len) {
    uint16_t crc = 0xFFFF;
    for(size_t i=0; i<len; i++) {
        crc ^= data[i];
        for(int bit=0; bit<8; bit++) {
            crc = (crc & 1) ? (uint16_t)((crc >> 1) ^ 0xA001) : (uint16_t)(crc >> 1);
        }
    }
    return crc;
}

static size_t finish(uint8_t *out, size_t len) {
    uint16_t crc = bq796xx_crc16(out, len);
    out[len++] = (uint8_t)(crc & 0xFF);
    out[len++] = (uint8_t)(crc >> 8);
    return len;
}

static size_t header(uint8_t *out, bq796xx_req_t type, uint8_t dev, uint16_t reg, size_t data_len) {
    size_t n = 0;
    out[n++] = (uint8_t)(0x80 | ((unsigned)type << 4) | (data_len - 1));
    if(bq796xx_req_is_single(type)) {
        out[n++] = dev;
    }
    out[n++] = (uint8_t)(reg >> 8);
    out[n++] = (uint8_t)(reg & 0xFF);
    return n;
}

size_t bq796xx_build_write(uint8_t *out, bq796xx_req_t type, uint8_t dev, uint16_t reg,
                           const uint8_t *data, size_t len) {
    bool is_write = type == BQ796XX_REQ_SINGLE_WRITE || type == BQ796XX_REQ_STACK_WRITE ||
        type == BQ796XX_REQ_BROADCAST_WRITE || type == BQ796XX_REQ_BROADCAST_WRITE_REVERSE;
    if(!is_write || len < 1 || len > BQ796XX_MAX_WRITE_DATA) {
        return 0;
    }
    size_t n = header(out, type, dev, reg, len);
    memcpy(&out[n], data, len);
    return finish(out, n + len);
}

size_t bq796xx_build_read(uint8_t *out, bq796xx_req_t type, uint8_t dev, uint16_t reg, size_t count) {
    bool is_read = type == BQ796XX_REQ_SINGLE_READ || type == BQ796XX_REQ_STACK_READ ||
        type == BQ796XX_REQ_BROADCAST_READ;
    if(!is_read || count < 1 || count > BQ796XX_MAX_RESPONSE_DATA) {
        return 0;
    }
    size_t n = header(out, type, dev, reg, 1);
    out[n++] = (uint8_t)(count - 1);
    return finish(out, n);
}

size_t bq796xx_frame_len(uint8_t init) {
    if(init & 0x80) {
        // Command: the device address is only there in single-device requests
        bq796xx_req_t type = (bq796xx_req_t)((init >> 4) & 0x7);
        return (bq796xx_req_is_single(type) ? 4u : 3u) + (init & 0x7u) + 1u + 2u;
    }
    return 4u + (init & 0x7Fu) + 1u + 2u;
}

size_t bq796xx_parse_command(const uint8_t *buf, size_t len, bq796xx_command_t *out) {
    if(len < 1 || !(buf[0] & 0x80)) {
        return 0;
    }
    size_t frame_len = bq796xx_frame_len(buf[0]);
    if(len < frame_len || bq796xx_crc16(buf, frame_len) != 0) {
        return 0;
    }
    bq796xx_req_t type = (bq796xx_req_t)((buf[0] >> 4) & 0x7);
    size_t n = 1;
    out->type = type;
    out->dev = bq796xx_req_is_single(type) ? buf[n++] : 0;
    out->reg = (uint16_t)((buf[n] << 8) | buf[n + 1]);
    n += 2;
    out->data = &buf[n];
    out->len = (uint8_t)((buf[0] & 0x7) + 1);
    return frame_len;
}

size_t bq796xx_parse_response(const uint8_t *buf, size_t len, bq796xx_response_t *out) {
    if(len < 1 || (buf[0] & 0x80)) {
        return 0;
    }
    size_t frame_len = bq796xx_frame_len(buf[0]);
    if(len < frame_len || bq796xx_crc16(buf, frame_len) != 0) {
        return 0;
    }
    out->dev = buf[1];
    out->reg = (uint16_t)((buf[2] << 8) | buf[3]);
    out->data = &buf[4];
    out->len = (uint8_t)((buf[0] & 0x7F) + 1);
    return frame_len;
}


void bq796xx_line_init(bq796xx_line_t *line) {
    memset(line, 0, sizeof(*line));
}

// Look for a complete frame at the start of the buffer. A candidate that
// fails its CRC means we are out of step (joined mid-frame, or lost a byte):
// drop its first byte and look again, so the frames that follow are found.
static bool try_frame(bq796xx_line_t *line) {
    while(line->frame_len > 0) {
        size_t need = bq796xx_frame_len(line->frame[0]);
        if(line->frame_len < need) {
            return false;
        }
        if(bq796xx_crc16(line->frame, need) == 0) {
            line->frames_ok++;
            line->frame_ready_len = (uint16_t)need;
            line->out_of_step = false;
            return true;
        }
        if(!line->out_of_step) {
            line->frames_bad++;
            line->out_of_step = true;
        }
        line->frame_len--;
        memmove(line->frame, &line->frame[1], line->frame_len);
    }
    return false;
}

static bool frame_byte(bq796xx_line_t *line, uint8_t byte, bool start_of_frame) {
    // With fault reporting on (DEV_CONF[FCOMM_EN], the reset default), a
    // device with a fault sets the start mark on the three address bytes of
    // the responses passing through it. There it doesn't start a frame.
    if(start_of_frame && line->frame_len >= 1 && line->frame_len <= 3 && !(line->frame[0] & 0x80)) {
        line->fault_marks++;
        start_of_frame = false;
    } else if(start_of_frame && line->frame_len > 3 && !(byte & 0x80)) {
        // A command always starts with its top bit set, so this is a fault
        // mark on a response's device address, and the byte before it was
        // that response's first. We were out of step (a damaged frame before
        // it): start again from there rather than lose this response too.
        line->fault_marks++;
        if(!line->out_of_step) {
            line->frames_bad++;
        }
        line->frame[0] = line->frame[line->frame_len - 1];
        line->frame_len = 1;
        line->out_of_step = false;
        start_of_frame = false;
    }
    if(start_of_frame && line->frame_len > 0) {
        // A new frame starts here, so whatever we were collecting never completed
        line->frames_bad++;
        line->frame_len = 0;
        line->out_of_step = false;
    }
    if(line->frame_len < sizeof(line->frame)) {
        line->frame[line->frame_len++] = byte;
    }
    return try_frame(line);
}

// Decode the 13 slots just collected and add the byte to the frame
static bq796xx_line_event_t take_byte(bq796xx_line_t *line) {
    const uint8_t *s = line->slots;
    bool start_of_frame = s[3] == BQ796XX_SYMBOL_ONE;
    uint8_t byte = 0;
    for(int bit=0; bit<8; bit++) {
        if(s[4 + bit] == BQ796XX_SYMBOL_ONE) {
            byte |= (uint8_t)(1u << bit);
        }
    }
    bool byte_error = s[12] == BQ796XX_SYMBOL_ONE;

    line->bytes++;
    if(byte_error) {
        line->byte_errors++;
    }
    return frame_byte(line, byte, start_of_frame) ? BQ796XX_LINE_FRAME : BQ796XX_LINE_NOTHING;
}

bq796xx_line_event_t bq796xx_line_feed(bq796xx_line_t *line, uint8_t symbol) {
    if(line->frame_ready_len > 0) {
        // The frame reported by the last call has been used; anything after it
        // in the buffer belongs to the next one
        line->frame_len = (uint16_t)(line->frame_len - line->frame_ready_len);
        memmove(line->frame, &line->frame[line->frame_ready_len], line->frame_len);
        line->frame_ready_len = 0;
    }

    if(symbol != BQ796XX_SYMBOL_GAP) {
        if(line->byte_taken) {
            // More pulses straight after a whole byte: it wasn't a clean one
            if(!line->overrun) {
                line->bad_groups++;
                line->overrun = true;
            }
            return BQ796XX_LINE_NOTHING;
        }
        if(symbol != BQ796XX_SYMBOL_ZERO && symbol != BQ796XX_SYMBOL_ONE) {
            line->bad = true;
        }
        if(line->num_slots < sizeof(line->slots)) {
            line->slots[line->num_slots] = symbol;
        }
        if(line->num_slots < UINT8_MAX) {
            line->num_slots++;
        }
        // A byte is complete at its 13th slot. Waiting for the gap after it
        // would lose the last byte of a burst: the snooper packs two symbols
        // into each byte it hands over, so that last gap can sit in its shift
        // register until the next burst arrives.
        const uint8_t *s = line->slots;
        if(line->num_slots == BQ796XX_SLOTS_PER_BYTE && !line->bad && s[0] == BQ796XX_SYMBOL_ZERO &&
                s[1] == BQ796XX_SYMBOL_ZERO && s[2] == BQ796XX_SYMBOL_ZERO) {
            line->byte_taken = true;
            return take_byte(line);
        }
        return BQ796XX_LINE_NOTHING;
    }

    // A gap: the group is complete
    uint8_t n = line->num_slots;
    bool bad = line->bad;
    bool taken = line->byte_taken;
    line->num_slots = 0;
    line->bad = false;
    line->byte_taken = false;
    line->overrun = false;
    if(n == 0 || taken) {
        return BQ796XX_LINE_NOTHING;
    }

    const uint8_t *s = line->slots;
    if(!bad && n == 4 && s[0] == BQ796XX_SYMBOL_ZERO && s[1] == BQ796XX_SYMBOL_ZERO &&
            s[2] == BQ796XX_SYMBOL_ONE && s[3] == BQ796XX_SYMBOL_ONE) {
        line->tone_pulses++;
        return BQ796XX_LINE_NOTHING;
    }
    // Anything else (too short, an unknown symbol, or 13 slots that don't
    // start with the preamble and the two SYNC zeros) is not a byte
    line->bad_groups++;
    return BQ796XX_LINE_NOTHING;
}

void bq796xx_line_idle(bq796xx_line_t *line) {
    if(line->frame_len > line->frame_ready_len || (line->num_slots > 0 && !line->byte_taken)) {
        line->frames_bad++;
    }
    line->frame_len = 0;
    line->frame_ready_len = 0;
    line->out_of_step = false;
    line->num_slots = 0;
    line->bad = false;
    line->byte_taken = false;
    line->overrun = false;
}

size_t bq796xx_line_encode(uint8_t byte, bool start_of_frame, uint8_t *symbols) {
    size_t n = 0;
    symbols[n++] = BQ796XX_SYMBOL_ZERO; // preamble
    symbols[n++] = BQ796XX_SYMBOL_ZERO; // SYNC
    symbols[n++] = BQ796XX_SYMBOL_ZERO;
    symbols[n++] = start_of_frame ? BQ796XX_SYMBOL_ONE : BQ796XX_SYMBOL_ZERO;
    for(int bit=0; bit<8; bit++) {
        symbols[n++] = (byte & (1u << bit)) ? BQ796XX_SYMBOL_ONE : BQ796XX_SYMBOL_ZERO;
    }
    symbols[n++] = BQ796XX_SYMBOL_ZERO; // no byte error
    symbols[n++] = BQ796XX_SYMBOL_GAP;
    return n;
}
