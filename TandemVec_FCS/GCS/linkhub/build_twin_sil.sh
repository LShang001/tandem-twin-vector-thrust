#!/usr/bin/env bash
# @file    build_twin_sil.sh
# @module  LinkHub/数字孪生
# @brief   手动从源码构建三款 PC 固件 SIL，供本地运行及桌面打包。
# @details 在仓库根用 Git Bash 执行 bash TandemVec_FCS/GCS/linkhub/build_twin_sil.sh
#          可执行程序写入 tmp/linkhub-sil/{tandem,coaxial,edf}，无需板卡或网络。
# @ref     test_host/fw_sil/build_and_run_{real,coaxial,singleedf}.sh
# @frame   N/A
# @units   N/A
set -eu

FW_DIR="$(cd "$(dirname "$0")/../.." && pwd)"
REPO_DIR="$(cd "$FW_DIR/.." && pwd)"
export FW_DIR REPO_DIR
cd "$FW_DIR"
out="$REPO_DIR/tmp/linkhub-sil"
mkdir -p "$out"
for dir in "$out" "$out/tandem" "$out/coaxial" "$out/edf"; do
  if [[ -L "$dir" ]]; then echo "拒绝符号链接输出目录 $dir" >&2; exit 1; fi
done

# 只在三个新程序都链接成功后解除标志。即使工作目录里有上次的程序，
# 编译失败或中断也不能把它当成本次构建的结果。
marker="$out/FAILED_OR_BUILDING"
printf '%s\n' "$$" > "$marker"
build_sil() {
  set -eu
  local out_root="$BIN_DIR"
  cd "$FW_DIR"
  export TMPDIR="$out_root" TEMP="$out_root" TMP="$out_root"
  # build_and_run_real.sh 声明了 EIGEN_SIL_FLAGS，但未将其传入编译命令。
  export EXTRA_CXXFLAGS='-DEIGEN_DONT_VECTORIZE -DEIGEN_DONT_PARALLELIZE'
  export EIGEN_SIL_FLAGS="$EXTRA_CXXFLAGS" OPT=-O2 CC=gcc CXX=g++
  local ext=''
  if [[ "$OSTYPE" == msys* || "$OSTYPE" == cygwin* ]]; then
    export CXX='g++ -static'  # 分发时不依赖开发机 PATH 中的 MinGW DLL
    ext=.exe
  fi
  BIN_DIR="$out_root/tandem" bash test_host/fw_sil/build_and_run_real.sh --build-only
  EXTRA_CXXFLAGS="$EXTRA_CXXFLAGS -DBFS_LINKHUB_MISSION" BIN_DIR="$out_root/coaxial" bash test_host/fw_sil/build_and_run_coaxial.sh --build-only
  # 单涵道入口构建后自行运行固定 40 s 定高场景，不支持 --build-only。
  BIN_DIR="$out_root/edf" bash test_host/fw_sil/build_and_run_singleedf.sh --build-only
  local bin
  for bin in tandem/fw_real coaxial/fw_coax edf/fw_sedf; do
    if [[ ! -s "$out_root/$bin$ext" || ! "$out_root/$bin$ext" -nt "$out_root/FAILED_OR_BUILDING" ]]; then
      echo "缺少本次构建产物 $bin$ext" >&2
      exit 1
    fi
  done
}

case "$OSTYPE" in
  msys*|cygwin*)
    export -f build_sil
    bash "$REPO_DIR/tools/with-ascii-bin.sh" --sub linkhub-sil -- bash -c build_sil
    ;;
  *) BIN_DIR="$out" build_sil ;;
esac
mv -- "$marker" "$out/LAST_SUCCESS"
echo 'LinkHub SIL 构建完成，输出到仓库 tmp/linkhub-sil'
