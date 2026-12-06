#ifndef CORE_INPUT_HANDLER_H
#define CORE_INPUT_HANDLER_H

#include <stdbool.h>
#include <stdint.h>

#define CORE_INPUT_HANDLER_NO_DEMOTE false
#define CORE_INPUT_HANDLER_STATE_ENABLED 0x01
#define CORE_INPUT_HANDLER_STATE_IRR 0x02

typedef struct core_input_handler_s {
    void (*callback)(struct core_input_handler_s *);
    bool (*check)(struct core_input_handler_s *);
    float input;
    float last_valid_input;
    float max_value;
    float min_value;
    bool can_demote;
    uint64_t fault_code;
    uint8_t state;
    float *demotion_input_list;
    float *max_value_list;
    float *min_value_list;
    size_t size;
    size_t capacity;
} core_input_handler_t;


void core_input_handler_init(core_input_handler_t *input_handler, float input, float max_value, float min_value, bool can_demote, int inital_capacity);

bool core_input_handler_set(core_input_handler_t *input_handler);

void core_input_handler_get(core_input_handler_t *input_handler);


#endif
