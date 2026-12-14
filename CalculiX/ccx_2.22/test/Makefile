# =============================================================================
#  CalculiX 官方测试套件 —— 构建/运行入口
# =============================================================================
#
#  数据来源
#  --------
#  本目录内容来自官方测试包 ccx_2.22.test.tar.bz2，在仓库根目录执行
#      tar -xjf /path/to/ccx_2.22.test.tar.bz2
#  会自动生成 CalculiX/ccx_2.22/test/（与 src/ 平级）。
#
#  常用命令
#  --------
#    make            等价于 make check：准备 + 跑全部算例 + 打印 PASS/FAIL
#    make check      完整回归检查（推荐，十几分钟）
#    make prepare    只做耦合算例的准备工作
#    make compare    只跑官方 compare 脚本
#    make valgrind   用 valgrind 跑一遍并统计内存泄漏（很慢）
#    make clean      删除算例产生的输出，保留随包提供的输入与参考文件
#    make distclean  连同随包解压出来的数据一起删除（需要重新解压测试包）
#
#  可覆盖的变量
#  ------------
#    CCX=/path/to/ccx_2.22     被测可执行文件（默认 ../src/ccx_2.22）
#    JOBS=N                    并发度（默认 = min(CPU 核数, 8)；JOBS=1 完全串行）
#    SKIP_SLOW=1               跳过耗时长的算例（名单见 slow_examples）
#    ONLY_SLOW=1               只跑耗时长的算例
#    SLOW_THRESHOLD=<秒>       定义“慢”的门限（默认 5 秒）
#    CCX_TIMEOUT=900           单个算例超时秒数（默认 900，空 = 不限制）
#
# =============================================================================

CCX ?= ../src/ccx_2.22
CCX_TIMEOUT ?= 900
JOBS ?=
SKIP_SLOW ?=
ONLY_SLOW ?=
SLOW_THRESHOLD ?= 5
INCLUDE_EXCLUDED ?=
export CCX
export CCX_TIMEOUT
export JOBS
export SKIP_SLOW
export ONLY_SLOW
export SLOW_THRESHOLD
export INCLUDE_EXCLUDED

# ---------------------------------------------------------------------------
#  CalculiX 运行时会写出的文件后缀（clean 用）
#  注意：.frd 里有 4 个是随包提供的（beamfrdwrite/masterII/masterhcf/twobeam），
#        它们被放在下面的 KEEP 里保护。
#  .dof/.sti/.str/.mas 是 *SUBSTRUCTURE MATRIX OUTPUT 的产物，
#  .fbd 是接触/间隙相关的输出。
# ---------------------------------------------------------------------------
GEN_EXT = dat frd cvg 12d sta mtx eig rfn equ out rin rout vwf net stm nam fcv \
          dof sti str mas fbd

# ---------------------------------------------------------------------------
#  clean 必须保护的文件：它们的名字和上面的后缀冲突，但不是运行产物
# ---------------------------------------------------------------------------
KEEP = Makefile compare compare_valgrind_leaks prepare check excluded_examples \
       slow_examples update_times datcheck.pl frdcheck.pl opt1.sh valgrind.awk \
       beamfrdwrite.frd masterII.frd masterhcf.frd twobeam.frd \
       beamfsuper.mass beamfsuper.stiff beampsuper.stiff beampsuper2.stiff \
       segmentsuper.mass segmentsuper.stiff opt2.fbl opt3.inc

# ---------------------------------------------------------------------------
#  distclean 额外删除的内容：全部来自官方测试包（见下面的规则）
# ---------------------------------------------------------------------------

.PHONY: all check prepare compare times valgrind clean distclean help

all: check

# --- 准备：处理算例之间的耦合关系 -------------------------------------------
# 有 6 个算例需要事先跑出别的算例的结果才能运行（restart 的读入部分和
# axrad2 的视角因子文件），详见 ./prepare 里的注释。
prepare:
	./prepare

# --- 运行官方比较脚本 --------------------------------------------------------
compare:
	./compare

# --- 一键回归检查 ------------------------------------------------------------
# ./check 会依次做 prepare -> compare -> 判定（error 文件必须为空），
# 最终打印 PASS/FAIL 并以退出码表示结果，适合脚本化/CI 使用。
check:
	./check

# --- 刷新慢算例基准表 --------------------------------------------------------
# 用最近一次 ./compare 的计时数据更新 slow_examples 里的耗时列。
times:
	./update_times

valgrind:
	./compare_valgrind_leaks

# --- 清理 --------------------------------------------------------------------
# 只删除运行产物；随包的 .inp / .ref 以及 KEEP 里的文件都会保留。
# .compare.work 是 ./compare 的工作目录（并行的隔离目录 + 每个算例的日志），
# 正常结束后会自动保留日志与失败算例的目录，这里负责彻底清掉。
clean:
	rm -rf .compare.work
	rm -f error.* temp.* abc valgrind.out
	@for e in $(GEN_EXT); do \
	  for f in *.$$e; do \
	    [ -e "$$f" ] || continue; \
	    case " $(KEEP) " in *" $$f "*) continue ;; esac; \
	    rm -f "$$f"; \
	  done; \
	done
	@echo "已清理运行产物（*.rfn.inp 由 ./compare 自己删除，这里保留）"

# 删除解压出来的官方数据，回到“只有脚本”的状态；下次测试前需要重新解压。
distclean:
	@echo "警告：将删除本目录下所有官方测试数据（*.inp / *.ref 及随包文件）"
	@echo "      重新测试前请再次执行： tar -xjf /path/to/ccx_2.22.test.tar.bz2"
	rm -f *.inp *.ref
	rm -f beamfrdwrite.frd masterII.frd masterhcf.frd twobeam.frd
	rm -f beamfsuper.mass beamfsuper.stiff beampsuper.stiff beampsuper2.stiff
	rm -f segmentsuper.mass segmentsuper.stiff opt2.fbl opt3.inc
	$(MAKE) clean

help:
	@echo "make            准备 + 跑算例 + 打印 PASS/FAIL（= make check）"
	@echo "make check      完整回归检查：error 文件必须为空才算通过"
	@echo "                默认并行用满所有 CPU 核；官方已知有问题的算例"
	@echo "                由 excluded_examples 排除，不参与运行"
	@echo "                可选: SKIP_SLOW=1 跳过慢算例; ONLY_SLOW=1 只跑慢算例;"
	@echo "                      SLOW_THRESHOLD=2 自定义门限; JOBS=1 完全串行;"
	@echo "                      INCLUDE_EXCLUDED=1 连被排除的算例也跑"
	@echo "make prepare    只做耦合算例的准备工作"
	@echo "make compare    只跑 compare 脚本"
	@echo "make times      用最近一次 compare 的计时刷新 slow_examples"
	@echo "make valgrind   用 valgrind 跑一遍"
	@echo "make clean      删除运行产物与工作目录，保留官方数据"
	@echo "make distclean  删除官方测试数据（需重新解压测试包）"
	@echo ""
	@echo "被测可执行文件 (CCX): $(CCX)"
	@echo "并发度        (JOBS): ${JOBS:-<自动 = CPU 核数，最多 8>}"
	@echo "慢算例门限 (SLOW_THRESHOLD): $(SLOW_THRESHOLD)s"
