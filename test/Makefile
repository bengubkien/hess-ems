CC           := gcc
SAN_FLAGS    := -fsanitize=address,undefined
CFLAGS       := -std=c11 -O2 -g -Wall -Wextra -Werror -Wpedantic -Wshadow \
                -Wdouble-promotion -Wfloat-conversion $(SAN_FLAGS) $(EXTRA_CFLAGS)
UNITY_CFLAGS := -std=c11 -O2 -w
LDFLAGS      := $(SAN_FLAGS)
LDLIBS       := -lm

APP   := ../firmware/App
INC   := -Iunity -I$(APP)/common -I$(APP)/model -I$(APP)/costate \
         -I$(APP)/ems -I$(APP)/pil -I$(APP)/generated
BUILD := build

vpath %.c $(APP)/common $(APP)/model $(APP)/costate $(APP)/ems $(APP)/pil $(APP)/generated

BINS := $(BUILD)/test_smoke $(BUILD)/test_fast_math $(BUILD)/test_ocv $(BUILD)/test_model \
        $(BUILD)/test_costate_lut $(BUILD)/test_costate_nn $(BUILD)/test_pmp \
        $(BUILD)/test_closed_loop $(BUILD)/test_pil_protocol $(BUILD)/test_pil_server

.PHONY: test clean
test: $(BINS)
	$(BUILD)/test_smoke
	$(BUILD)/test_fast_math
	$(BUILD)/test_ocv
	$(BUILD)/test_model
	$(BUILD)/test_costate_lut
	$(BUILD)/test_costate_nn
	$(BUILD)/test_pmp
	$(BUILD)/test_closed_loop
	$(BUILD)/test_pil_protocol
	$(BUILD)/test_pil_server

$(BUILD)/test_smoke: $(BUILD)/test_smoke.o $(BUILD)/unity.o
	$(CC) $(LDFLAGS) $^ $(LDLIBS) -o $@

$(BUILD)/test_fast_math: $(BUILD)/fast_math.o $(BUILD)/test_fast_math.o $(BUILD)/unity.o
	$(CC) $(LDFLAGS) $^ $(LDLIBS) -o $@

$(BUILD)/test_ocv: $(BUILD)/ocv.o $(BUILD)/params.o $(BUILD)/test_ocv.o \
                   $(BUILD)/vec_io.o $(BUILD)/unity.o
	$(CC) $(LDFLAGS) $^ $(LDLIBS) -o $@

$(BUILD)/test_model: $(BUILD)/model.o $(BUILD)/ocv.o $(BUILD)/params.o \
                     $(BUILD)/test_model.o $(BUILD)/unity.o
	$(CC) $(LDFLAGS) $^ $(LDLIBS) -o $@

$(BUILD)/test_costate_lut: $(BUILD)/costate_lut.o $(BUILD)/lut_data.o \
                           $(BUILD)/test_costate_lut.o $(BUILD)/vec_io.o $(BUILD)/unity.o
	$(CC) $(LDFLAGS) $^ $(LDLIBS) -o $@

$(BUILD)/test_costate_nn: $(BUILD)/costate_nn.o $(BUILD)/fast_math.o $(BUILD)/nn_data.o \
                          $(BUILD)/test_costate_nn.o $(BUILD)/vec_io.o $(BUILD)/unity.o
	$(CC) $(LDFLAGS) $^ $(LDLIBS) -o $@

$(BUILD)/test_pmp: $(BUILD)/pmp.o $(BUILD)/costate_lut.o $(BUILD)/costate_nn.o \
                   $(BUILD)/fast_math.o $(BUILD)/ocv.o $(BUILD)/params.o \
                   $(BUILD)/lut_data.o $(BUILD)/nn_data.o \
                   $(BUILD)/test_pmp.o $(BUILD)/vec_io.o $(BUILD)/unity.o
	$(CC) $(LDFLAGS) $^ $(LDLIBS) -o $@

$(BUILD)/test_closed_loop: $(BUILD)/pmp.o $(BUILD)/model.o $(BUILD)/costate_lut.o \
                           $(BUILD)/costate_nn.o $(BUILD)/fast_math.o $(BUILD)/ocv.o \
                           $(BUILD)/params.o $(BUILD)/lut_data.o $(BUILD)/nn_data.o \
                           $(BUILD)/test_closed_loop.o $(BUILD)/vec_io.o $(BUILD)/unity.o
	$(CC) $(LDFLAGS) $^ $(LDLIBS) -o $@

$(BUILD)/test_pil_protocol: $(BUILD)/pil_protocol.o $(BUILD)/test_pil_protocol.o $(BUILD)/unity.o
	$(CC) $(LDFLAGS) $^ $(LDLIBS) -o $@

$(BUILD)/test_pil_server: $(BUILD)/pil_server.o $(BUILD)/pil_protocol.o $(BUILD)/pmp.o \
                          $(BUILD)/costate_lut.o $(BUILD)/costate_nn.o $(BUILD)/fast_math.o \
                          $(BUILD)/ocv.o $(BUILD)/params.o $(BUILD)/lut_data.o $(BUILD)/nn_data.o \
                          $(BUILD)/test_pil_server.o $(BUILD)/unity.o
	$(CC) $(LDFLAGS) $^ $(LDLIBS) -o $@

$(BUILD)/unity.o: unity/unity.c | $(BUILD)
	$(CC) $(UNITY_CFLAGS) $(INC) -c $< -o $@

$(BUILD)/%.o: %.c | $(BUILD)
	$(CC) $(CFLAGS) -MMD -MP $(INC) -c $< -o $@

-include $(wildcard $(BUILD)/*.d)

$(BUILD):
	mkdir -p $(BUILD)

clean:
	rm -rf $(BUILD)
