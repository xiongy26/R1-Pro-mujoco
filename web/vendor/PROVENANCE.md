# 浏览器运行时来源

- MuJoCo：官方 `@mujoco/mujoco` 3.13.0 单线程构建（运行时 `mj_versionString()` 已确认）。
  本次从本机 `g1-sports-demo/vendor/mujoco/` 的现成官方发行文件复制到项目内，
  不复制该项目应用代码。上游为 <https://github.com/google-deepmind/mujoco>，Apache-2.0，
  许可证见 `mujoco/LICENSE`。
- Three.js：r180（`three.core.js` 内 `REVISION='180'`），从本机
  `g1-sports-demo/vendor/three/` 的官方发行文件复制。上游为
  <https://github.com/mrdoob/three.js/tree/r180>，MIT，许可证见 `three/LICENSE`。
- 应用渲染器和控制器在当前项目编写；运行不依赖上述其他项目路径。

## SHA-256

```text
cb6752b9eab4f4cf9eac57911b58fea48cb808f323a563674f051935794fccdb  mujoco/mujoco.js
41dce8820addd75f9d4f6cbb11ff136ecdbaaa29541db4c323ce2d9e4c8a7661  mujoco/mujoco.wasm
c8211c69345d2e9949dc7a8ac969380497aa0600a5a8ac6a459c8cd02dd9cb8a  three/three.module.js
eb077d2417f61d3e6d9264c317cabc4ea35769ed6b0ab533067292a550784c20  three/three.core.js
b97879c748170baadeb3fb84cea1ffdf4674e283dc06042f34e2acb95a76042c  three/controls/OrbitControls.js
```
