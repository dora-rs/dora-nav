#include "node_api.h"

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

struct Context {
    FILE *events;
    FILE *outputs;
    unsigned sends;
    unsigned fail_send;
};

struct Event {
    int code;
    size_t len;
    char data[];
};

static void log_call(int code) {
    FILE *log = fopen(getenv("STUB_CALLS"), "ab");
    if (!log || fputc(code, log) == EOF || fclose(log) != 0)
        abort();
}

static void write_bytes(FILE *file, const void *data, size_t len) {
    if (fwrite(data, 1, len, file) != len)
        abort();
}

void *init_dora_context_from_env(void) {
    log_call('I');
    if (getenv("STUB_FAIL_INIT"))
        return NULL;

    struct Context *context = calloc(1, sizeof(*context));
    if (!context)
        abort();

    context->events = fopen(getenv("STUB_EVENTS"), "rb");
    context->outputs = fopen(getenv("STUB_OUTPUTS"), "wb");
    if (!context->events || !context->outputs)
        abort();

    const char *fail = getenv("STUB_FAIL_SEND");
    if (fail)
        context->fail_send = (unsigned)strtoul(fail, NULL, 10);
    return context;
}

void free_dora_context(void *raw) {
    struct Context *context = raw;
    if (fclose(context->events) != 0 || fclose(context->outputs) != 0)
        abort();
    free(context);
    log_call('C');
}

void *dora_next_event(void *raw) {
    struct Context *context = raw;
    int code = fgetc(context->events);
    if (code == EOF) {
        log_call('X');
        return NULL;
    }

    unsigned char header[4];
    if (fread(header, 1, sizeof(header), context->events) != sizeof(header))
        abort();
    uint32_t len = (uint32_t)header[0] | (uint32_t)header[1] << 8 |
                   (uint32_t)header[2] << 16 | (uint32_t)header[3] << 24;
    struct Event *event = malloc(sizeof(*event) + len);
    if (!event || fread(event->data, 1, len, context->events) != len)
        abort();
    event->code = code;
    event->len = len;
    log_call('E');
    return event;
}

void free_dora_event(void *raw) {
    struct Event *event = raw;
    memset(event->data, 0xff, event->len);
    free(event);
    log_call('F');
}

DoraEventType read_dora_event_type(void *raw) {
    const struct Event *event = raw;
    switch (event->code) {
    case 'S': return DoraEventType_Stop;
    case 'C': return DoraEventType_InputClosed;
    case 'E': return DoraEventType_Error;
    case 'U': return DoraEventType_Unknown;
    case 'T': return (DoraEventType)37;
    default: return DoraEventType_Input;
    }
}

void read_dora_input_id(void *raw, char **out, size_t *len) {
    const struct Event *event = raw;
    switch (event->code) {
    case 'P':
        *out = "pointcloud";
        *len = 10;
        return;
    case 'R':
        *out = "other";
        *len = 5;
        return;
    case 'B':
        *out = "\xff";
        *len = 1;
        return;
    case 'J':
        *out = NULL;
        *len = 3;
        return;
    case 'K':
        *out = "imu";
        *len = SIZE_MAX;
        return;
    case 'L':
        *out = "imu";
        *len = 0;
        return;
    default:
        *out = "imu";
        *len = 3;
    }
}

void read_dora_input_data(void *raw, char **out, size_t *len) {
    struct Event *event = raw;
    *out = event->code == 'N' ? NULL : event->data;
    *len = event->code == 'H' ? SIZE_MAX : event->len;
}

int dora_send_output(void *raw, const char *id, size_t id_len,
                     const char *data, size_t data_len) {
    struct Context *context = raw;
    log_call('O');
    if (++context->sends == context->fail_send)
        return -1;

    if (id_len > UINT8_MAX || data_len > UINT32_MAX)
        abort();
    unsigned char header[] = {
        (unsigned char)id_len,
        (unsigned char)data_len, (unsigned char)(data_len >> 8),
        (unsigned char)(data_len >> 16), (unsigned char)(data_len >> 24)
    };
    write_bytes(context->outputs, header, sizeof(header));
    write_bytes(context->outputs, id, id_len);
    write_bytes(context->outputs, data, data_len);
    return 0;
}

/* The shim must hide non-ABI symbols from native SDK objects. */
int stub_private_symbol(void) {
    return 42;
}
