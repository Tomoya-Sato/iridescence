# Windows環境でのビルド手順

iridescence を Windows 上で pixi + vcpkg + colcon + Visual Studio Build Tools を使ってビルドする方法をまとめます。

## 前提条件

以下がインストール済みであること:

- **Visual Studio Build Tools** (または Visual Studio Community/Professional) — C++ワークロード含む
- **vcpkg** — `C:\dev\vcpkg` にクローン済み、`bootstrap-vcpkg.bat` 実行済み

## 1. pixi のインストール

pixi は cmake, ninja, colcon の管理に使用します。

```powershell
irm https://pixi.sh/install.ps1 | iex
```

インストール後、シェルを再起動するか `%USERPROFILE%\.pixi\bin` を PATH に追加してください。

## 2. リポジトリのクローン

```bash
git clone https://github.com/koide3/iridescence.git --recursive
cd iridescence
```

`--recursive` でサブモジュール (imgui, implot, ImGuizmo, portable-file-dialogs, pybind11) も取得します。

既にクローン済みでサブモジュールが未取得の場合:

```bash
git submodule update --init --recursive
```

## 3. pixi 環境のセットアップ

リポジトリルートに `pixi.toml` を作成します:

```toml
[project]
name = "iridescence"
version = "1.0.1"
description = "3D visualization library for rapid prototyping"
channels = ["conda-forge"]
platforms = ["win-64"]

[dependencies]
cmake = ">=3.16"
ninja = "*"
colcon-common-extensions = "*"
colcon-cmake = "*"
```

pixi 環境をインストールします:

```bash
pixi install
```

## 4. vcpkg 依存パッケージの設定

リポジトリルートに `vcpkg.json` を作成します:

```json
{
  "name": "iridescence",
  "version": "1.0.1",
  "dependencies": [
    "glm",
    "glfw3",
    "eigen3",
    "libpng",
    "libjpeg-turbo"
  ]
}
```

vcpkg でパッケージをインストールします:

```bash
vcpkg install --triplet x64-windows
```

> **補足**: assimp もオプションで追加可能ですが、vcpkg のバージョンによっては pugixml の展開に失敗することがあります。assimp がなくても本体ライブラリと大半の example はビルドできます。

## 5. ビルド

### ビルドスクリプト (build.bat)

Visual Studio の環境変数と pixi のツールを同時に使うため、バッチファイルでビルドします。

`build.bat` を作成してください (パスは環境に合わせて変更):

```bat
@echo off
rem === Visual Studio 環境のセットアップ ===
rem パスはインストール先に合わせて変更してください
call "C:\Program Files\Microsoft Visual Studio\2022\Community\VC\Auxiliary\Build\vcvarsall.bat" x64
if errorlevel 1 (
    echo ERROR: Failed to set up VS environment
    exit /b 1
)
echo VS environment set up successfully

cd /d "%~dp0"

rem === pixi 環境のツールを PATH に追加 ===
set "PIXI_ENV=%~dp0.pixi\envs\default"
set "PATH=%PIXI_ENV%\Scripts;%PIXI_ENV%\Library\bin;%PIXI_ENV%;%PATH%"

rem === colcon でビルド ===
echo Running colcon build...
colcon build --paths . --cmake-args ^
    -DCMAKE_TOOLCHAIN_FILE=C:/dev/vcpkg/scripts/buildsystems/vcpkg.cmake ^
    -DVCPKG_TARGET_TRIPLET=x64-windows ^
    -DVCPKG_APPLOCAL_DEPS=OFF ^
    -DBUILD_EXAMPLES=ON ^
    -G Ninja
echo Build exit code: %ERRORLEVEL%
exit /b %ERRORLEVEL%
```

> **重要**: `vcvarsall.bat` のパスは Visual Studio のバージョン・エディションにより異なります。`vswhere.exe` で確認できます:
> ```bat
> "C:\Program Files (x86)\Microsoft Visual Studio\Installer\vswhere.exe" -all -property installationPath
> ```

ビルドを実行します:

```bat
build.bat
```

ビルド成果物は `build\iridescence\` に出力されます。

## 6. DLL のコピー

`VCPKG_APPLOCAL_DEPS=OFF` を指定しているため、実行に必要な DLL を手動でコピーします:

```bash
copy vcpkg_installed\x64-windows\debug\bin\*.dll build\iridescence\
```

## 7. 実行

```bash
cd build\iridescence
01_light_viewer_basic.exe
```

3Dビューアのウィンドウが開けば成功です。

## ソースコードの修正点

元のリポジトリに対して以下の修正が必要です:

### `src/glk/path_std.cpp` — パス区切り文字の修正

`find_file` 関数内で `itr->path().string()` を使うと、Windows ではバックスラッシュ (`\`) が返されるため、フォワードスラッシュ (`/`) で記述された検索パターン (`"shader/rainbow.vert"`) とマッチしません。

`generic_string()` を使うことで、プラットフォームに依存しないフォワードスラッシュのパスが返されるようになります。

```diff
  for (; itr != end; itr++) {
-     if (itr->path().string().find(path) != std::string::npos) {
-       std::string found = itr->path().string();
+     std::string found = itr->path().generic_string();
+     if (found.find(path) != std::string::npos) {
        return found.substr(0, found.size() - path.size() - 1);
      }
  }
```

### `CMakeLists.txt` — assimp 未使用時の ext_model_viewer スキップ

`ext_model_viewer` は `glk::load_mesh_model` (assimp 依存) を使用するため、assimp が見つからない場合にリンクエラーになります。以下を examples の foreach ループ内に追加します:

```cmake
if(${example_name} STREQUAL "ext_model_viewer" AND NOT ${assimp_FOUND})
  continue()
endif()
```

## トラブルシューティング

### `No CMAKE_C_COMPILER could be found`

`vcvarsall.bat` が正しく実行されていません。`build.bat` 内のパスを確認してください。`pixi run colcon` を直接使うと pixi が PATH を上書きして VS 環境が失われるため、`build.bat` 方式を使う必要があります。

### `data directory not found!!` で起動時にクラッシュ

`src/glk/path_std.cpp` の `generic_string()` 修正が適用されていない可能性があります。上記の修正を適用してリビルドしてください。

### vcpkg の pugixml 展開エラー

`vcpkg update` と `bootstrap-vcpkg.bat` を再実行してください。それでも解決しない場合は、`vcpkg.json` から assimp を除外してビルドできます。
