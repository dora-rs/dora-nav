#pragma once

#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

enum DoraEventType {
  DoraEventType_Stop = 0,
  DoraEventType_Input = 1,
  DoraEventType_InputClosed = 2,
  DoraEventType_Error = 3,
};

void* init_dora_context_from_env(void);
void free_dora_context(void* context);
void* dora_next_event(void* context);
void free_dora_event(void* event);
enum DoraEventType read_dora_event_type(void* event);
void read_dora_input_id(void* event, char** out_ptr, size_t* out_len);
void read_dora_input_data(void* event, char** out_ptr, size_t* out_len);
int dora_send_output(void* context, const char* id_ptr, size_t id_len,
                     const char* data_ptr, size_t data_len);

#ifdef __cplusplus
}
#endif
