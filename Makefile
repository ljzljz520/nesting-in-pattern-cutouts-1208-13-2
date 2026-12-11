# NestRing - native ring-pattern nesting workbench
# Zero mandatory external dependencies: C++17 + zlib (PNG) + optional X11 (GUI).

CXX      ?= g++
CXXFLAGS ?= -std=c++17 -O3 -Wall -Wextra -Wno-unused-parameter -Wno-sign-compare -I src -I src/core
LDFLAGS  ?=
LDLIBS   ?= -lz -lpthread

BUILD    := build
CORE_OBJ := $(BUILD)/core/geom.o $(BUILD)/core/io.o \
            $(BUILD)/core/bvh.o $(BUILD)/core/solver.o $(BUILD)/core/generate.o \
            $(BUILD)/core/render.o $(BUILD)/core/png.o $(BUILD)/core/cut.o \
            $(BUILD)/core/json_writer.o $(BUILD)/core/liner.o $(BUILD)/core/linergen.o

X11_CFLAGS := $(shell pkg-config --cflags x11 2>/dev/null)
X11_LIBS   := $(shell pkg-config --libs x11 2>/dev/null || echo -lX11)

APPS := ringgen nestnative nestref nestcrosscheck nestcut nestview nestliner

.PHONY: all data test smoke acceptance clean view

all: $(APPS)

$(BUILD)/core/%.o: src/core/%.cpp
	@mkdir -p $(@D)
	$(CXX) $(CXXFLAGS) $(X11_CFLAGS) -c $< -o $@

$(BUILD)/apps/%.o: src/apps/%.cpp
	@mkdir -p $(@D)
	$(CXX) $(CXXFLAGS) $(X11_CFLAGS) -c $< -o $@

$(BUILD)/libnestcore.a: $(CORE_OBJ)
	ar rcs $@ $^

ringgen:    $(BUILD)/apps/ringgen.o    $(BUILD)/libnestcore.a
nestnative: $(BUILD)/apps/nestnative.o $(BUILD)/libnestcore.a
nestref:    $(BUILD)/apps/nestref.o     $(BUILD)/libnestcore.a
nestcrosscheck: $(BUILD)/apps/nestcrosscheck.o $(BUILD)/libnestcore.a
nestcut:    $(BUILD)/apps/nestcut.o    $(BUILD)/libnestcore.a
nestliner:  $(BUILD)/apps/nestliner.o  $(BUILD)/libnestcore.a
nestview:   $(BUILD)/apps/nestview.o   $(BUILD)/core/x11view.o $(BUILD)/libnestcore.a
	$(CXX) $(CXXFLAGS) $(X11_CFLAGS) $^ -o $(BUILD)/nestview $(LDFLAGS) $(X11_LIBS) $(LDLIBS)

ringgen nestnative nestref nestcrosscheck nestcut nestliner:
	$(CXX) $(CXXFLAGS) $< -Wl,--start-group $(BUILD)/libnestcore.a -Wl,--end-group -o $(BUILD)/$@ $(LDFLAGS) $(LDLIBS)

$(BUILD)/core/x11view.o: src/core/x11view.cpp
	@mkdir -p $(@D)
	$(CXX) $(CXXFLAGS) $(X11_CFLAGS) -c $< -o $@

# Full-scale deterministic corpus: 30 ring patterns, exactly 3,000,000 edges,
# 250 slots x 20 pieces = 5000 local placement trials.
data: ringgen
	./$(BUILD)/ringgen --dir data --edge-total 3000000 --patterns 30 --slots 250

# Fast functional smoke on a small corpus (seconds).
smoke: ringgen nestnative nestref nestcrosscheck nestcut nestview nestliner
	rm -rf /tmp/nest-smoke && mkdir -p /tmp/nest-smoke
	./$(BUILD)/ringgen --dir /tmp/nest-smoke --edge-total 60000 --patterns 30 --slots 40 --liner-holes 240 --liner-defects 8
	./$(BUILD)/nestnative --data /tmp/nest-smoke --out /tmp/nest-smoke/native.json
	./$(BUILD)/nestref    --data /tmp/nest-smoke --out /tmp/nest-smoke/ref.json
	./$(BUILD)/nestcrosscheck --native /tmp/nest-smoke/native.json --ref /tmp/nest-smoke/ref.json --out /tmp/nest-smoke/cross.json
	./$(BUILD)/nestcut --data /tmp/nest-smoke --native /tmp/nest-smoke/native.json --out /tmp/nest-smoke/cut.json --svg /tmp/nest-smoke/cut_samples.svg --shotdir /tmp/nest-smoke/views
	./$(BUILD)/nestview --selftest --data /tmp/nest-smoke --outdir /tmp/nest-smoke/views
	./$(BUILD)/nestliner --data /tmp/nest-smoke --out /tmp/nest-smoke/liner_results.json --tags /tmp/nest-smoke/liner_tags.json --engine native --threads 4
	./$(BUILD)/nestliner --data /tmp/nest-smoke --out /tmp/nest-smoke/liner_ref.json --engine ref
	./$(BUILD)/nestliner --cross --native /tmp/nest-smoke/liner_results.json --ref /tmp/nest-smoke/liner_ref.json --out /tmp/nest-smoke/liner_cross.json
	./$(BUILD)/nestview --liner-selftest --data /tmp/nest-smoke --outdir /tmp/nest-smoke/liner_views --liner-results /tmp/nest-smoke/liner_results.json --liner-tags /tmp/nest-smoke/liner_tags.json
	./$(BUILD)/nestliner --data /tmp/nest-smoke --results /tmp/nest-smoke/liner_results.json --tags /tmp/nest-smoke/liner_tags.json --detail AT000001 --shot /tmp/nest-smoke/liner_views/recall_tag.png

test: smoke

# Full acceptance pipeline with the exact performance contract.
acceptance: all data
	bash scripts/acceptance.sh

view: all
	./$(BUILD)/nestview --data data

clean:
	rm -rf $(BUILD)
