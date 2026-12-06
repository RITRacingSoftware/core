#include "core_config.h"
#include "input_handler.h"
#include "timeout.h"

#include <stdio.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <stm32g4xx_hal.h>

//Helpers
bool core_input_handler_check_demotion(core_input_handler_t *input_handler){
    return input_handler->can_demote || !(input_handle->demotion_input_list);
}

void core_input_handler_add_demotion_input(core_input_handler_t *input_handler, float new_input){
    //resize list to account for more new inputs
    if(input_handler->size == input_handler->capacity){
        size_t new_capacity = (input_handler->capacity == 0) ? 1 : (input_handler->capacity * 2);
        int *temp = realloc(input_handler->demotion_input_list, new_capacity * sizeof(float)); 
        input_handler->demotion_input_list = temp;
        input_handler->capacity = new_capacity;
    }
    
    input_handler->demotion_input_list[input_handler->size++] = new_input;
}

void core_input_handler_add_max_value(){
    //resize list to account for more new inputs
    if(input_handler->size == input_handler->capacity){
        size_t new_capacity = (input_handler->capacity == 0) ? 1 : (input_handler->capacity * 2);
        int *temp = realloc(input_handler->max_value_list, new_capacity * sizeof(float)); 
        input_handler->demotion_input_list = temp;
        input_handler->capacity = new_capacity;
    }
    
    input_handler->demotion_input_list[input_handler->size++] = new_input;

}

//void core_input_handler_add_min_value(){}

void core_input_handler_init(core_input_handler_t *input_handler, float input, float max_value, float min_value, bool can_demote, int inital_capacity){
    input_handler->input = input;
    input_handler->max_value = max_value;
    input_handler->min_value = min_value;
    input_handler->can_demote = can_demote;
    input_handler->demotion_input_list = NULL;
    input_handler->max_value_list = NULL;
    input_handler->min_value_list = NULL;
    input_handler->size = 0;
    input_handler->capacity = inital_capacity;
}

bool core_input_handler_set(core_input_handler_t *input_handler){
    if((input_handler->input <= input_handler->max_value && input_handler->input >= input_handler->min_value) || (input_handler->input == input_handler->last_valid_input && input_handler->input != 0)){
        input_handler->last_valid_input = input_handler->input;
        input_handler->state = CORE_INPUT_HANDLER_STATE_ENABLED;
        return true;
    }
    else{
        input_handler->state = CORE_INPUT_HANDLER_STATE_IRR;
        return false;
    }
}

void core_input_handler_get(core_input_handler_t *input_handler){
    if(input_handler->state != CORE_INPUT_HANDLER_STATE_ENABLED && core_input_handler_check_demotion(input_handler) != CORE_INPUT_HANDLER_NO_DEMOTE){
        for(int i = 0; i < ; i++){
            input_handler->input = input_handler->demotion_input_list[i];
            
        } 
    } 
    else{
        input_handler->callback();
    }

}



