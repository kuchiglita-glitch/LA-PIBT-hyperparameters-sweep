# ============================================================================
# la_mapf -- сборка без CMake (CMakeLists.txt даёт то же самое).
#
#   make                 собрать всё в release: библиотеку, run_one, gen_bench, тесты
#   make test            собрать и прогнать все тесты
#   make scenarios       сгенерировать сценарии рядом с картами (tools/make_scenarios.py)
#   make help            список целей
#
# Режим: make MODE=debug (или make debug). BUILD из окружения не читается: conda задаёт
# BUILD=<триплет платформы>. CXXFLAGS / LDFLAGS из окружения добавляются к нашим флагам.
# ============================================================================

# компилятор по умолчанию -- c++ (g++ на Linux, clang++ на macOS); CXX из окружения уважается
ifeq ($(origin CXX),default)
  CXX := c++
endif
OUT      ?= build
STD      ?= c++17

# make BUILD=debug из командной строки тоже работает
ifeq ($(origin BUILD),command line)
  MODE ?= $(BUILD)
endif
MODE     ?= release

WARN     := -Wall -Wextra -Wno-unused-parameter
# -MMD -MP: правка .hpp пересобирает ровно то, что от него зависит
DEPFLAGS := -MMD -MP
BASEFLAGS := -std=$(STD) $(WARN) $(DEPFLAGS) -I.

ifeq ($(MODE),debug)
  # ASSERT остаются включёнными: ошибку в работе с футпринтами проще поймать проверками
  OPTFLAGS := -O0 -g -fsanitize=address,undefined -fno-omit-frame-pointer
  LDEXTRA  := -fsanitize=address,undefined
  BINDIR   := $(OUT)/debug
else ifeq ($(MODE),release)
  OPTFLAGS := -O2 -DNDEBUG
  LDEXTRA  :=
  BINDIR   := $(OUT)
else
  $(error MODE должен быть release или debug, получено: $(MODE))
endif

ALL_CXXFLAGS := $(BASEFLAGS) $(OPTFLAGS) $(CXXFLAGS)
ALL_LDFLAGS  := $(LDFLAGS) $(LDEXTRA)
LDLIBS   := -lpthread

OBJDIR := $(OUT)/obj/$(MODE)
LIB    := $(OBJDIR)/libla_mapf_core.a

LIB_DIRS := utils environment \
            algorithms/common algorithms/pibt algorithms/epibt algorithms/sqm \
            algorithms/md_pibt algorithms/hetpibt algorithms/pp \
            metrics benchmarks runner
LIB_SRCS := $(foreach d,$(LIB_DIRS),$(wildcard $(d)/*.cpp))
LIB_OBJS := $(LIB_SRCS:%.cpp=$(OBJDIR)/%.o)

SCRIPT_SRCS := $(wildcard scripts/*.cpp)
SCRIPT_BINS := $(patsubst scripts/%.cpp,$(BINDIR)/%,$(SCRIPT_SRCS))

TEST_SRCS := $(wildcard tests/*.cpp)
TEST_BINS := $(patsubst tests/%.cpp,$(BINDIR)/%,$(TEST_SRCS))
TEST_NAMES := $(notdir $(TEST_BINS))

DEPS := $(LIB_OBJS:.o=.d) \
        $(patsubst scripts/%.cpp,$(OBJDIR)/scripts/%.d,$(SCRIPT_SRCS)) \
        $(patsubst tests/%.cpp,$(OBJDIR)/tests/%.d,$(TEST_SRCS))

.PHONY: all lib tools tests test check debug release clean distclean help \
        scenarios scenarios-check viz-deps list-tests $(addprefix test-,$(TEST_NAMES))

all: lib tools tests ## собрать всё (release)

lib: $(LIB) ## только библиотеку

tools: $(SCRIPT_BINS) ## только исполняемые файлы (run_one, gen_bench)

tests: $(TEST_BINS) ## собрать тесты, не запуская

# по порядку, до первого падения: тесты идут от геометрии к планировщикам
test: tests ## собрать и прогнать все тесты
	@failed=""; \
	for t in $(TEST_BINS); do \
	  printf '\n=== %s ===\n' "$$t"; \
	  if ! $$t; then failed="$$failed $$t"; break; fi; \
	done; \
	if [ -n "$$failed" ]; then printf '\nFAILED:%s\n' "$$failed"; exit 1; fi; \
	printf '\nвсе тесты пройдены (%s)\n' "$(words $(TEST_BINS))"

check: test ## синоним test

$(addprefix test-,$(TEST_NAMES)): test-%: $(BINDIR)/%
	$<

list-tests: ## доступные тесты (make test-<имя>)
	@for t in $(TEST_NAMES); do echo "  make test-$$t"; done

release: ## всё в release (-O2 -DNDEBUG), бинарники в build/
	@$(MAKE) --no-print-directory MODE=release all

debug: ## всё с ASan+UBSan, бинарники в build/debug/
	@$(MAKE) --no-print-directory MODE=debug all

# ---- сценарии ---------------------------------------------------------------
SC_MAPS  ?= random-128-128-10-la,warehouse-la,room-128-128-la
SC_SEEDS ?= 1-10
SC_KIND  ?= both
SC_ARGS  ?=

scenarios: ## сценарии maps/<map>/scen/{homo,hetero}/ (SC_MAPS, SC_SEEDS, SC_KIND, SC_ARGS)
	python3 tools/make_scenarios.py --maps=$(SC_MAPS) --seeds=$(SC_SEEDS) --kind=$(SC_KIND) $(SC_ARGS)

scenarios-check: $(BINDIR)/run_one ## проверить все сценарии (Python + загрузка в C++)
	python3 tools/check_scenarios.py --maps=all --cpp=2

viz-deps: ## зависимости Python (numpy, scipy, matplotlib)
	python3 -m pip install -r tools/requirements.txt

clean: ## удалить объектные файлы и бинарники
	$(RM) -r $(OUT)/obj $(SCRIPT_BINS) $(TEST_BINS)
	$(RM) -r $(OUT)/debug

distclean: ## удалить каталог сборки целиком
	$(RM) -r $(OUT)

$(LIB): $(LIB_OBJS)
	@mkdir -p $(dir $@)
	$(AR) rcs $@ $^

$(OBJDIR)/%.o: %.cpp Makefile
	@mkdir -p $(dir $@)
	$(CXX) $(ALL_CXXFLAGS) -c $< -o $@

# тесты проверяют через assert(): -UNDEBUG даже в release; библиотека -- с NDEBUG
$(OBJDIR)/tests/%.o: tests/%.cpp Makefile
	@mkdir -p $(dir $@)
	$(CXX) $(ALL_CXXFLAGS) -UNDEBUG -c $< -o $@

.SECONDARY:

$(BINDIR)/%: $(OBJDIR)/scripts/%.o $(LIB)
	@mkdir -p $(dir $@)
	$(CXX) $(ALL_LDFLAGS) $< $(LIB) $(LDLIBS) -o $@

$(BINDIR)/%: $(OBJDIR)/tests/%.o $(LIB)
	@mkdir -p $(dir $@)
	$(CXX) $(ALL_LDFLAGS) $< $(LIB) $(LDLIBS) -o $@

help: ## этот список
	@grep -hE '^[a-zA-Z_-]+:.*?## .*$$' $(MAKEFILE_LIST) \
	  | awk 'BEGIN {FS = ":.*?## "}; {printf "  %-16s %s\n", $$1, $$2}'
	@echo "  MODE=release|debug  CXX=$(CXX)  OUT=$(OUT)"

-include $(DEPS)
