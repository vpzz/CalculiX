#!/bin/sh

#
#   Optimization demo (beam). Sequential runs of opt1 -> opt2 -> opt3.
#   Needs CalculiX GraphiX (cgx) on the PATH and perl.
#   Override the solver executable with CCX=/path/to/ccx_2.22.
#

CCX=${CCX:-../src/ccx_2.22}

if [ ! -x "$CCX" ]; then
	echo "error: CalculiX executable not found or not executable: $CCX"
	exit 1
fi

# run a sensitivity analysis for the beam

"$CCX" opt1

# rename the file controlling the mesh modification

mv opt1.equ opt2.inp

# calculating the mesh modification

"$CCX" opt2

# adding the mesh modification to the coordinates

cgx -b opt2.fbl

# renaming NNall into Nall

perl -pi -e 's/NNall/Nall/g' Nall.msh

# running the sensitivity analysis for the once-optimized-beam

rm -f opt3.inc
mv Nall.msh opt3.inc
"$CCX" opt3
