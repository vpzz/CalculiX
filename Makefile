# =============================================================================
#  CalculiX CrunchiX 2.22 — 顶层构建 / 测试入口
# =============================================================================
#
#  一条命令跑通（构建 + 官方测试 + PASS/FAIL 结论）：
#
#      make check              # 并行跑测试，默认最多 8 个 CPU 核
#      make check JOBS=1       # 完全串行（与官方脚本行为逐字节一致）
#
#  如果嫌慢，可以跳过耗时长的算例（名单与实测耗时见 test/slow_examples）：
#
#      make check SKIP_SLOW=1                  # 跳过 >5s 的 17 个，省约 47% 负载
#      make check SKIP_SLOW=1 SLOW_THRESHOLD=2 # 跳过 >2s 的 47 个，省约 75% 负载
#      make check ONLY_SLOW=1                  # 只跑慢算例，用于单独验证它们
#
#  测试并行说明：605 个算例彼此基本独立，compare 会把它们分发到多个 worker，
#  每个算例在自己的临时目录里运行（避免 spooles.out / contact.fbd 这类固定名字
#  的中间文件互相覆盖），结束后按原顺序汇总结果，输出与串行完全一致。
#
#  其它常用命令
#  ------------
#    make              构建（已构建且源码没变时是空操作）
#    make -j8          并行构建（4 核机器上首次构建约 2~3 分钟）
#    make arpack       强制重建 ARPACK
#    make spooles      强制重建 SPOOLES
#    make install      安装成 $(PREFIX)/ccx（默认 /usr/local/bin，需要 sudo）
#    make clean        删除编译产物，保留源码与测试数据
#    make distclean    clean + 删除测试包解压出来的数据
#
#  目录结构
#  --------
#    ARPACK/                   特征值库（Fortran） -> libarpack_INTEL.a
#    SPOOLES.2.2/              稀疏直接求解器（C） -> spooles.a
#    CalculiX/ccx_2.22/src/    主程序             -> ccx_2.22
#    CalculiX/ccx_2.22/test/   官方测试套件（来自 ccx_2.22.test.tar.bz2）
#
#  依赖
#  ----
#    gcc、gfortran、make、perl（测试脚本 datcheck.pl / frdcheck.pl 需要）
#
# =============================================================================

PREFIX ?= /usr/local/bin

# 构建/测试默认并发上限（避免占满全部 CPU 线程）
JOBS ?= 8
export JOBS

ARPACK_LIB  = ARPACK/libarpack_INTEL.a
SPOOLES_LIB = SPOOLES.2.2/spooles.a
CCX_BIN     = CalculiX/ccx_2.22/src/ccx_2.22

.PHONY: all ccx arpack spooles check install clean distclean

all: ccx

# ---------------------------------------------------------------------------
#  第三方库
# ---------------------------------------------------------------------------
#  以“库文件”作为目标：文件已存在就不再重新构建，避免每次 make 都重跑一遍
#  第三方库的编译流程（ARPACK/SPOOLES 自身的 Makefile 里 lib 是伪目标，无法
#  做增量判断）。需要强制重建时用下面的 arpack / spooles 目标。
$(ARPACK_LIB):
	$(MAKE) -C ARPACK lib

$(SPOOLES_LIB):
	$(MAKE) -C SPOOLES.2.2 lib

#  强制重建（总是执行）
arpack:
	$(MAKE) -C ARPACK lib

spooles:
	$(MAKE) -C SPOOLES.2.2 lib

# ---------------------------------------------------------------------------
#  主程序
# ---------------------------------------------------------------------------
#  ccx 是伪目标，每次都进入 src/ 让 src/Makefile 做增量判断；第三方库只在
#  库文件缺失时才会被构建。
ccx: $(ARPACK_LIB) $(SPOOLES_LIB)
	$(MAKE) -C CalculiX/ccx_2.22/src

# ---------------------------------------------------------------------------
#  安装
# ---------------------------------------------------------------------------
install: ccx
	sudo install -m 755 $(CCX_BIN) $(PREFIX)/ccx

# ---------------------------------------------------------------------------
#  测试
# ---------------------------------------------------------------------------
#  check 会依次执行：
#    1) 准备有耦合关系的算例（restart 链、axrad2 的视角因子文件，带缓存）
#    2) 运行算例并与参考结果比较；官方已知有问题的 6 个算例按
#       test/excluded_examples 排除，不参与运行
#    3) error 文件必须为空才算通过，打印 PASS/FAIL
#  通过时退出码为 0，可直接用于 CI。4 核上约 2 分钟。
#  想连被排除的算例一起跑：make check INCLUDE_EXCLUDED=1
check: ccx
	$(MAKE) -C CalculiX/ccx_2.22/test check

# ---------------------------------------------------------------------------
#  清理
# ---------------------------------------------------------------------------
#  只删除编译产物与测试运行输出，源码和官方测试数据都保留。
clean:
	-$(MAKE) -C ARPACK clean
	-$(MAKE) -C SPOOLES.2.2 clean
	-$(MAKE) -C CalculiX/ccx_2.22/src clean
	-$(MAKE) -C CalculiX/ccx_2.22/test clean

#  再删掉测试包解压出来的数据；下次测试前需要重新解压 ccx_2.22.test.tar.bz2。
distclean: clean
	-$(MAKE) -C CalculiX/ccx_2.22/test distclean
