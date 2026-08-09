#!/data/data/com.termux/files/usr/bin/bash
set -e
cd ~/saeg
CC=aarch64-linux-android-clang++
mkdir -p apk/build/classes apk/build/lib/arm64-v8a
$CC -O2 -shared -fPIC -o apk/build/lib/arm64-v8a/libsaeggl.so native/saeggl.cpp -lGLESv3 -lEGL -llog
javac -classpath android.jar -d apk/build/classes apk/src/com/saeg/sim/MainActivity.java
d8 apk/build/classes/com/saeg/sim/*.class --output apk/build
aapt2 link -I android.jar --manifest apk/AndroidManifest.xml -o apk/build/base.apk
cd apk/build && zip -u base.apk classes.dex && zip -r -u base.apk lib && cd ../..
zipalign -f 4 apk/build/base.apk apk/build/aligned.apk
apksigner sign --ks apk/ks2.jks --ks-pass pass:android --key-pass pass:android --out apk/build/saeg.apk apk/build/aligned.apk
cp apk/build/saeg.apk ~/storage/shared/Download/saeg.apk
echo "GLES APK готов"
