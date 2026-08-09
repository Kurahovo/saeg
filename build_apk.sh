#!/data/data/com.termux/files/usr/bin/bash
set -e
cd ~/saeg
NC=${1:-sample4.nc}; R=${2:-4}; TOL=${3:-0.001}
clang++ -std=c++17 -O2 saeg_run.cpp -o saeg_run
./saeg_run $NC $R simv9.html $TOL
mkdir -p apk/assets apk/build/classes
cp simv9.html apk/assets/sim.html
javac -classpath android.jar -d apk/build/classes apk/src/com/saeg/sim/MainActivity.java
d8 apk/build/classes/com/saeg/sim/MainActivity.class --output apk/build
aapt2 link -I android.jar --manifest apk/AndroidManifest.xml -A apk/assets -o apk/build/base.apk
cd apk/build && zip -u base.apk classes.dex && cd ../..
zipalign -f 4 apk/build/base.apk apk/build/aligned.apk
apksigner sign --ks apk/ks2.jks --ks-pass pass:android --key-pass pass:android --out apk/build/saeg.apk apk/build/aligned.apk
cp apk/build/saeg.apk ~/storage/shared/Download/saeg.apk
echo "APK готов: Download/saeg.apk ($NC R$R tol=$TOL)"
