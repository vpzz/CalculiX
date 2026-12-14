# =============================================================================
#  CalculiX CrunchiX 2.22 — 主程序构建
# =============================================================================
#
#  设计要点
#  --------
#  1) 源文件不再手工维护列表：用 `find` 自动扫描 src/ 下的 *.f / *.c。
#     重构时（移动文件、把 .f 改写成 .c、新增/删除文件）**不需要改这个文件**，
#     只需要维护下面的“排除清单”。
#
#  2) 目标文件全部放在 build/ 目录，目录结构与源码树镜像：
#         build/Mesh/createtet.o         <-  Mesh/createtet.f
#         build/ccx_2.22.a               所有目标文件打成的静态库
#         ccx_2.22                       最终可执行文件
#     这样源码树里不会再散落 .o 文件。
#
#  3) 编译顺序无关：工程里的 Fortran 全是固定格式的 subroutine/function，
#     没有 module，因此可以安全地并行编译（make -j）。
#
#  4) 若从零开始，只需在仓库根目录执行 `make -j`；详细说明见根目录 README.md。
#
# =============================================================================

# ---------------------------------------------------------------------------
#  编译器与编译选项
# ---------------------------------------------------------------------------
CC = gcc
FC = gfortran

# 依赖库位置（相对本目录 = CalculiX/ccx_2.22/src）
SPOOLES_DIR = ../../../SPOOLES.2.2
ARPACK_DIR  = ../../../ARPACK

# C 选项
#   -I$(SPOOLES_DIR)        查找 SPOOLES 头文件
#   -DARCH=Linux            告诉 CalculiX.h 用哪种符号修饰规则（Linux 下 Fortran
#                           符号是 name_）
#   -DSPOOLES -DARPACK      启用这两个求解器后端
#   -DMATRIXSTORAGE         启用子结构/矩阵存储功能（substructure 等算例需要）
#   -DNETWORKOUT            启用网络单元输出
#   -fopenmp                与链接选项保持一致（工程里只有 pastix.c 用了 omp）
CFLAGS = -Wall -g -O -fopenmp \
         -Wno-unused-function -Wno-unused-but-set-variable \
         -Wno-unused-variable -Wno-maybe-uninitialized \
         -I $(SPOOLES_DIR) -DARCH=Linux -DSPOOLES -DARPACK \
         -DMATRIXSTORAGE -DNETWORKOUT

# Fortran 选项
#   -std=legacy             允许编译老式 Fortran 写法（gfortran 8+ 必需）
#   -fopenmp                让 use omp_lib / OpenMP 语义生效
#   -Wno-unused-dummy-argument 等：老代码里未使用的哑元/变量很多，屏蔽噪声
FFLAGS = -Wall -g -O -fopenmp -std=legacy \
         -Wno-unused-label -Wno-maybe-uninitialized \
         -Wno-unused-dummy-argument -Wno-unused-variable

# 链接：静态库的先后顺序有意义，spooles.a 与 libarpack 放在最后
LIBS = $(SPOOLES_DIR)/spooles.a $(ARPACK_DIR)/libarpack_INTEL.a -lpthread -lm

# ---------------------------------------------------------------------------
#  源文件自动发现
# ---------------------------------------------------------------------------
#  排除清单（这些文件不能被单独编译）：
#    ./gauss.f  ./xlocal.f      被其它 .f 通过 include "../gauss.f" 引用的
#                               文本片段，里面没有程序单元
#    ./CFD/gapcon.f             Subroutine/gapcon.f 的逐字节副本，
#                               两个都编会造成重复符号
#    ./Keywords/restarts.f      restarts.f 的副本（只差一段注释），同理
#    ./ccx_2.22.c               main() 所在文件，单独编译并链接
#
#  如果以后移除/合并了这些副本，可以相应精简排除清单。
EXCLUDE_F = ./gauss.f ./xlocal.f ./CFD/gapcon.f ./Keywords/restarts.f

SRC_F = $(filter-out $(EXCLUDE_F),$(shell find . -name '*.f' | sort))
SRC_C = $(filter-out ./ccx_2.22.c,$(shell find . -name '*.c' | sort))

OBJ_F = $(patsubst ./%.f,build/%.o,$(SRC_F))
OBJ_C = $(patsubst ./%.c,build/%.o,$(SRC_C))
OBJ   = $(OBJ_F) $(OBJ_C)

MAIN_OBJ = build/ccx_2.22.o
LIB      = build/ccx_2.22.a
TARGET   = ccx_2.22

.PHONY: all sources clean

all: $(TARGET)

# ---------------------------------------------------------------------------
#  编译规则
# ---------------------------------------------------------------------------
#  $(dir $@) 是目标文件所在目录（如 build/Mesh/），先建目录再编译。
#  gfortran/gcc 解析源码里的相对 include 路径（如 "../gauss.f"、
#  "../Include/CalculiX.h"）时以**源文件所在目录**为基准，所以输出到 build/
#  不影响 include。
build/%.o: ./%.f
	@mkdir -p $(dir $@)
	$(FC) $(FFLAGS) -c $< -o $@

build/%.o: ./%.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -c $< -o $@

# ---------------------------------------------------------------------------
#  归档与链接
# ---------------------------------------------------------------------------
#  先删掉旧库再重建，保证成员集合与当前源文件完全一致（避免遗留已删除文件的 .o）
$(LIB): $(OBJ)
	rm -f $@
	$(AR) rcs $@ $(OBJ)

#  用 gfortran 链接：它会自动带上 Fortran 运行库与 libgomp
$(TARGET): $(MAIN_OBJ) $(LIB)
	$(FC) $(FFLAGS) -o $@ $(MAIN_OBJ) $(LIB) $(LIBS)

# ---------------------------------------------------------------------------
#  辅助目标
# ---------------------------------------------------------------------------
#  打印本次实际参与编译的源文件数量，便于确认自动发现是否正常
sources:
	@echo "Fortran 源文件: $(words $(SRC_F))"
	@echo "C 源文件      : $(words $(SRC_C))"
	@echo "目标文件总数  : $(words $(OBJ))"

#  性能剖析：用 callgrind 跑最小的 beamp 算例，结果在 callgrind.out.* 里，
#  可以用 kcachegrind 打开查看热点。
.PHONY: profile
profile: $(TARGET)
	rm -f callgrind.out.*
	valgrind --tool=callgrind --compress-strings=no --compress-pos=no \
	    --collect-jumps=yes ./$(TARGET) -i ../test/beamp
	-kcachegrind callgrind.out.*

clean:
	rm -rf build $(TARGET)
	rm -f *.expand */*.expand *.png *.pdf callgrind.out.*
	rm -f input.* spooles.out .vscode-ctags .ctags tags
