// Tauri 构建脚本：生成上下文与 Windows 资源（图标/清单）
// app_manifest 声明本 crate 自定义命令，才会生成 allow-open-external 权限供 capability 引用
fn main() {
    tauri_build::try_build(
        tauri_build::Attributes::new().app_manifest(
            tauri_build::AppManifest::new().commands(&["open_external"]),
        ),
    )
    .expect("tauri build script failed");
}
