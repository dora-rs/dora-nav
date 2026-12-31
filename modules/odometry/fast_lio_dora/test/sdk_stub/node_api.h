#ifndef TEST_DORA_NODE_API_H
#define TEST_DORA_NODE_API_H

#include <stddef.h>

typedef enum DoraEventType {
    DoraEventType_Stop,
    DoraEventType_Input,
    DoraEventType_InputClosed,
    DoraEventType_Error,
    DoraEventType_Unknown
} DoraEventType;

void *init_dora_context_from_env(void);
void free_dora_context(void *context);
void *dora_next_event(void *context);
void free_dora_event(void *event);
DoraEventType read_dora_event_type(void *event);
void read_dora_input_id(void *event, char **out, size_t *len);
void read_dora_input_data(void *event, char **out, size_t *len);
int dora_send_output(void *context, const char *id, size_t id_len,
                     const char *data, size_t data_len);

#endif
