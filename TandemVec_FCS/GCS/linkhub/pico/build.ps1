# 仅使用已有 JDK 和 Android SDK，输出独立的头显本机入口。开发签名只在本地保存。
param([string]$Sdk="$env:LOCALAPPDATA/Android/Sdk")
$ErrorActionPreference='Stop'
$PSNativeCommandUseErrorActionPreference=$true
$tools="$Sdk/build-tools/35.0.1"
$android="$Sdk/platforms/android-35/android.jar"
$out=Join-Path (Resolve-Path "$PSScriptRoot/../../../..") 'tmp/linkhub-wireless'
$work="$out/build-$(Get-Date -Format yyyyMMddHHmmssfff)"
$web="$PSScriptRoot/../web"
New-Item -ItemType Directory -Path "$work/classes","$work/dex","$work/assets/web/js/space","$work/assets/web/js/widgets","$work/assets/web/js/xr/vendor","$work/assets/web/css" | Out-Null
foreach($file in 'ar.html','css/ar.css','js/core.js','js/link-diagnostic.js','js/charts.js','js/att3d.js','js/widgets/gnss.js','js/xr/vendor/graphics.js','js/xr/vendor/three-LICENSE.txt'){
    Copy-Item -LiteralPath "$web/$file" -Destination "$work/assets/web/$file"
}
Copy-Item "$web/js/space/*.js" -Destination "$work/assets/web/js/space"
$java=(Get-ChildItem -LiteralPath $PSScriptRoot -Filter '*.java').FullName
& javac -encoding UTF-8 -source 8 -target 8 -bootclasspath "$android;$tools/core-lambda-stubs.jar" -d "$work/classes" @java
& jar cf "$work/classes.jar" -C "$work/classes" .
& "$tools/d8.bat" --min-api 26 --lib $android --output "$work/dex" "$work/classes.jar"
& "$tools/aapt2.exe" link -o "$work/base.apk" --manifest "$PSScriptRoot/AndroidManifest.xml" -I $android
New-Item -ItemType Directory -Path "$work/dex/lib/arm64-v8a" | Out-Null
& "$Sdk/ndk/28.2.13676358/toolchains/llvm/prebuilt/windows-x86_64/bin/clang.exe" --target=aarch64-linux-android26 -shared -fPIC '-Wl,-z,max-page-size=16384' -o "$work/dex/lib/arm64-v8a/liblinkhub_platform.so" "$PSScriptRoot/platform.c"
# 用 jar 统一 ZIP 路径分隔符，避免 Windows 打包后 Android 读不到嵌套网页文件。
& jar uf "$work/base.apk" -C "$work/dex" classes.dex -C "$work/dex" lib -C $work assets
if ('assets/web/ar.html' -notin (& jar tf "$work/base.apk")) { throw '头显页面路径无效' }
& "$tools/zipalign.exe" -f 4 "$work/base.apk" "$work/aligned.apk"
$store="$out/local-dev.p12"
if(!(Test-Path $store)){
    & keytool -genkeypair -keystore $store -storepass android -keypass android -storetype PKCS12 -alias dev -keyalg RSA -keysize 3072 -validity 3650 -dname 'CN=LinkHub Local Development'
}
$apk="$work/LinkHub-AR-WiFi.apk"
& "$tools/apksigner.bat" sign --ks $store --ks-pass pass:android --out $apk "$work/aligned.apk"
& "$tools/apksigner.bat" verify --verbose $apk
Get-Item $apk | Format-List FullName,Length
