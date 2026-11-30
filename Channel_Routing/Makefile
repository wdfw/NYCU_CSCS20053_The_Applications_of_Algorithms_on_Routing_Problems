CXX := g++
CXXFLAGS := -std=c++17 -g -static -O3
PYTHON ?= python3

SRCDIR := src
OBJDIR := obj
BINDIR := bin
TESTDIR := tescases
RESULTDIR := results
IMGDIR := images
TOOLDIR := tools
TARGET := $(BINDIR)/Lab1

SRCS := $(wildcard $(SRCDIR)/*.cpp)
OBJS := $(patsubst $(SRCDIR)/%.cpp,$(OBJDIR)/%.o,$(SRCS))
DEPS := $(OBJS:.o=.d)
CASES := $(basename $(notdir $(wildcard $(TESTDIR)/*.txt)))
TEST_TARGETS := $(addprefix test_,$(CASES))
SHORT_TEST_TARGETS := $(addprefix test_30s_,$(CASES))
SHOW_TARGETS := $(addprefix show_,$(CASES))
VERIFY_TARGETS := $(addprefix verify_,$(CASES))

.PHONY: all clean $(TEST_TARGETS) $(SHORT_TEST_TARGETS) $(SHOW_TARGETS) $(VERIFY_TARGETS)
.DELETE_ON_ERROR:

all: $(TARGET)

$(TARGET): $(OBJS) | $(BINDIR)
	$(CXX) $(CXXFLAGS) $(LDFLAGS) $^ $(LDLIBS) -o $@

$(OBJDIR)/%.o: $(SRCDIR)/%.cpp | $(OBJDIR)
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) -MMD -MP -c $< -o $@

$(OBJDIR) $(BINDIR) $(RESULTDIR) $(IMGDIR):
	mkdir -p $@

$(TEST_TARGETS): test_%: $(TARGET) $(TESTDIR)/%.txt | $(RESULTDIR)
	./$(TARGET) $(TESTDIR)/$*.txt $(RESULTDIR)/$*.txt

$(SHORT_TEST_TARGETS): test_30s_%: $(TARGET) $(TESTDIR)/%.txt | $(RESULTDIR)
	./$(TARGET) $(TESTDIR)/$*.txt $(RESULTDIR)/$*.txt --time 30

$(SHOW_TARGETS): show_%: $(TESTDIR)/%.txt $(TOOLDIR)/plotter.py | $(IMGDIR)
	@test -f $(RESULTDIR)/$*.txt || { echo "Missing $(RESULTDIR)/$*.txt; run make test_$* first."; exit 1; }
	$(PYTHON) $(TOOLDIR)/plotter.py --in_file $(TESTDIR)/$*.txt --out_file $(RESULTDIR)/$*.txt --img_name $(IMGDIR)/$*.png

$(VERIFY_TARGETS): verify_%: $(TESTDIR)/%.txt $(TOOLDIR)/verifier.py
	@test -f $(RESULTDIR)/$*.txt || { echo "Missing $(RESULTDIR)/$*.txt; run make test_$* first."; exit 1; }
	$(PYTHON) $(TOOLDIR)/verifier.py $(TESTDIR)/$*.txt $(RESULTDIR)/$*.txt

clean:
	rm -rf $(OBJDIR)
	rm -f $(TARGET)

-include $(DEPS)
