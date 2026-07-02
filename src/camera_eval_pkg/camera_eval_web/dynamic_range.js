const DEFAULT_SAT_THRESHOLD = 245;
const DEFAULT_DARK_THRESHOLD = 30;
const LIVE_IMAGE_MAX_AGE_SEC = 3;

const state = {
  statusTimer: null,
  stream: "camera",
  streamSrc: "",
  lastStatus: null,
  cameraOptions: null,
  exposureOptions: null,
  imageWidth: 640,
  imageHeight: 480,
  roi: { x: 0, y: 0, w: 640, h: 480 },
  roiMode: "full",
  allowStatusRoiSync: true,
  drag: null,
  busy: false,
  saving: false,
  savingImage: false,
  lastSavePath: "",
  lastImageSavePath: "",
};

const els = {
  bridgeNote: document.querySelector("#dynamicRangeBridgeNote"),
  startBtn: document.querySelector("#dynamicRangeStartBtn"),
  saveResultBtn: document.querySelector("#dynamicRangeSaveResultBtn"),
  saveTestImageBtn: document.querySelector("#dynamicRangeSaveTestImageBtn"),
  stopBtn: document.querySelector("#dynamicRangeStopBtn"),
  restartBtn: document.querySelector("#dynamicRangeRestartBtn"),
  statusPill: document.querySelector("#dynamicRangeStatusPill"),
  liveImage: document.querySelector("#dynamicRangeLiveImage"),
  imageStage: document.querySelector("#dynamicRangeImageStage"),
  imagePlaceholder: document.querySelector("#dynamicRangeImagePlaceholder"),
  tabButtons: document.querySelectorAll(".tab-button"),
  roiLayer: document.querySelector("#dynamicRangeRoiLayer"),
  roiBox: document.querySelector("#dynamicRangeRoiBox"),
  progressFill: document.querySelector("#dynamicRangeProgressFill"),
  progressText: document.querySelector("#dynamicRangeProgressText"),
  sceneText: document.querySelector("#dynamicRangeSceneText"),
  pSatText: document.querySelector("#dynamicRangePSatText"),
  pDarkText: document.querySelector("#dynamicRangePDarkText"),
  minChannelText: document.querySelector("#dynamicRangeMinChannelText"),
  maxChannelText: document.querySelector("#dynamicRangeMaxChannelText"),
  textureText: document.querySelector("#dynamicRangeTextureText"),
  resultPSat: document.querySelector("#dynamicRangeResultPSat"),
  resultPDark: document.querySelector("#dynamicRangeResultPDark"),
  resultTexture: document.querySelector("#dynamicRangeResultTexture"),
  resultMinGray: document.querySelector("#dynamicRangeResultMinGray"),
  resultMaxChannel: document.querySelector("#dynamicRangeResultMaxChannel"),
  resultScene: document.querySelector("#dynamicRangeResultScene"),
  resultRoi: document.querySelector("#dynamicRangeResultRoi"),
  resultFrames: document.querySelector("#dynamicRangeResultFrames"),
  resultPSatRow: document.querySelector("#dynamicRangeResultPSatRow"),
  resultPDarkRow: document.querySelector("#dynamicRangeResultPDarkRow"),
  resultTextureRow: document.querySelector("#dynamicRangeResultTextureRow"),
  resultMinStats: document.querySelector("#dynamicRangeResultMinStats"),
  resultMaxStats: document.querySelector("#dynamicRangeResultMaxStats"),
  resultThresholds: document.querySelector("#dynamicRangeResultThresholds"),
  resultBasis: document.querySelector("#dynamicRangeResultBasis"),
  resultStatus: document.querySelector("#dynamicRangeResultStatus"),
  resultPath: document.querySelector("#dynamicRangeResultPath"),
  samplesHint: document.querySelector("#dynamicRangeSamplesHint"),
  sampleRows: document.querySelector("#dynamicRangeSampleRows"),
  imageTopicInput: document.querySelector("#dynamicRangeImageTopicInput"),
  sampleCountInput: document.querySelector("#dynamicRangeSampleCountInput"),
  sceneSelect: document.querySelector("#dynamicRangeSceneSelect"),
  satThresholdInput: document.querySelector("#dynamicRangeSatThresholdInput"),
  darkThresholdInput: document.querySelector("#dynamicRangeDarkThresholdInput"),
  roiModeSelect: document.querySelector("#dynamicRangeRoiModeSelect"),
  roiXInput: document.querySelector("#dynamicRangeRoiXInput"),
  roiYInput: document.querySelector("#dynamicRangeRoiYInput"),
  roiWInput: document.querySelector("#dynamicRangeRoiWInput"),
  roiHInput: document.querySelector("#dynamicRangeRoiHInput"),
  startCameraInput: document.querySelector("#dynamicRangeStartCameraInput"),
  videoDeviceInput: document.querySelector("#dynamicRangeVideoDeviceInput"),
  cameraFormatSelect: document.querySelector("#dynamicRangeCameraFormatSelect"),
  refreshCameraOptionsBtn: document.querySelector("#dynamicRangeRefreshCameraOptionsBtn"),
  autoExposureInput: document.querySelector("#dynamicRangeAutoExposureInput"),
  exposureTimeField: document.querySelector("#dynamicRangeExposureTimeField"),
  exposureTimeInput: document.querySelector("#dynamicRangeExposureTimeInput"),
  exposureReference: document.querySelector("#dynamicRangeExposureReference"),
};

function numberValue(input, fallback) {
  const value = Number(input.value);
  return Number.isFinite(value) ? Math.round(value) : fallback;
}

function normalizeImageSource(value) {
  const source = String(value || "").trim();
  if (!source || source === "默认图像流") {
    return "/image_raw";
  }
  return source.startsWith("/") ? source : `/${source}`;
}

function currentConfig() {
  const cameraFormat = selectedCameraFormat();
  const sampleCount = Math.max(1, numberValue(els.sampleCountInput, 30));
  return {
    image_topic: normalizeImageSource(els.imageTopicInput.value),
    sample_count: sampleCount,
    capture_count: sampleCount,
    scene: els.sceneSelect.value || "场景1",
    roi_mode: state.roiMode,
    roi_x: state.roi.x,
    roi_y: state.roi.y,
    roi_w: state.roi.w,
    roi_h: state.roi.h,
    sat_threshold: clampThreshold(numberValue(els.satThresholdInput, DEFAULT_SAT_THRESHOLD)),
    dark_threshold: clampThreshold(numberValue(els.darkThresholdInput, DEFAULT_DARK_THRESHOLD)),
    start_camera: els.startCameraInput.checked,
    video_device: els.videoDeviceInput.value.trim() || "/dev/video0",
    pixel_format: cameraFormat.pixel_format,
    image_width: cameraFormat.image_width,
    image_height: cameraFormat.image_height,
    framerate: cameraFormat.framerate,
    auto_exposure: els.autoExposureInput.checked,
    exposure_time_absolute: Math.max(1, numberValue(els.exposureTimeInput, 166)),
  };
}

function selectedCameraFormat() {
  const option = els.cameraFormatSelect.selectedOptions[0];
  if (!option || !option.dataset.pixelFormat) {
    return {
      pixel_format: "yuyv2rgb",
      image_width: 640,
      image_height: 480,
      framerate: 30,
    };
  }
  return {
    pixel_format: option.dataset.pixelFormat,
    image_width: Math.max(1, Number(option.dataset.width) || 640),
    image_height: Math.max(1, Number(option.dataset.height) || 480),
    framerate: Math.max(1, Number(option.dataset.framerate) || 30),
  };
}

function clampThreshold(value) {
  return Math.max(0, Math.min(255, Number.isFinite(value) ? value : 0));
}

function formatNumber(value, digits = 2) {
  if (value === null || value === undefined || Number.isNaN(Number(value))) {
    return "--";
  }
  return Number(value).toFixed(digits);
}

function formatPercent(value) {
  const text = formatNumber(value, 2);
  return text === "--" ? "--" : `${text}%`;
}

function formatInteger(value) {
  if (value === null || value === undefined || Number.isNaN(Number(value))) {
    return "--";
  }
  return String(Math.round(Number(value)));
}

function formatBasis(saturationBasis, darkBasis) {
  const sat = saturationBasis === "gray"
    ? "灰度 >= 阈值"
    : "任一通道 >= 阈值";
  const dark = darkBasis === "all_channels"
    ? "所有通道 <= 阈值"
    : "灰度亮度 <= 阈值";
  return `${sat}；${dark}`;
}

function receivedAgeSec(info) {
  const received = Number(info && info.received_sec);
  if (!Number.isFinite(received) || received <= 0) {
    return Number.POSITIVE_INFINITY;
  }
  return (Date.now() / 1000) - received;
}

function hasFreshImage(info) {
  return receivedAgeSec(info) <= LIVE_IMAGE_MAX_AGE_SEC;
}

function sleep(ms) {
  return new Promise((resolve) => window.setTimeout(resolve, ms));
}

function escapeHtml(value) {
  return String(value)
    .replaceAll("&", "&amp;")
    .replaceAll("<", "&lt;")
    .replaceAll(">", "&gt;")
    .replaceAll('"', "&quot;")
    .replaceAll("'", "&#39;");
}

function formatUserError(message) {
  const text = String(message || "").trim();
  if (!text) {
    return "";
  }
  return text
    .replaceAll("image_topic", "图像话题")
    .replaceAll("ROS topic", "图像话题")
    .replaceAll("ROS2", "本地服务")
    .replaceAll("video_device", "摄像头设备")
    .replaceAll("sample_count", "采集帧数")
    .replaceAll("sat_threshold", "过曝阈值")
    .replaceAll("dark_threshold", "过暗阈值")
    .replaceAll("/image_raw", "默认图像流")
    .replaceAll("topic", "图像流");
}

async function requestJson(url, options = {}) {
  const response = await fetch(url, {
    cache: "no-store",
    ...options,
    headers: {
      "Content-Type": "application/json",
      ...(options.headers || {}),
    },
  });
  const text = await response.text();
  let data = {};
  try {
    data = text ? JSON.parse(text) : {};
  } catch (error) {
    if (url === "/api/resultsnew/save" && response.status === 404) {
      throw new Error("保存接口还没有加载，请重启本地 server.py 后再保存。");
    }
    throw new Error(response.ok ? "本地服务返回内容异常。" : `本地服务请求失败（HTTP ${response.status}）。`);
  }
  if (!response.ok || data.ok === false) {
    if (url === "/api/resultsnew/save" && response.status === 404) {
      throw new Error("保存接口还没有加载，请重启本地 server.py 后再保存。");
    }
    throw new Error(data.error || data.error_message || `HTTP ${response.status}`);
  }
  return data;
}

async function loadCameraOptions() {
  const device = encodeURIComponent(els.videoDeviceInput.value.trim() || "/dev/video0");
  setCameraFormatPlaceholder("正在读取摄像头支持项...");
  try {
    const data = await requestJson(`/api/camera_options?video_device=${device}`);
    state.cameraOptions = data;
    renderCameraFormats(data.formats || []);
    renderExposureOptions(data.exposure || {});
  } catch (error) {
    state.cameraOptions = null;
    state.exposureOptions = null;
    setCameraFormatPlaceholder("读取失败，使用默认 640x480");
    els.autoExposureInput.disabled = false;
    els.autoExposureInput.checked = true;
    els.exposureTimeInput.value = "166";
    els.exposureReference.textContent = `参考值：166；${formatUserError(error.message)}`;
    updateExposureUI();
  }
}

function setCameraFormatPlaceholder(text) {
  const option = document.createElement("option");
  option.value = "";
  option.textContent = text;
  els.cameraFormatSelect.replaceChildren(option);
}

function renderCameraFormats(formats) {
  if (!formats.length) {
    setCameraFormatPlaceholder("未读取到支持项，使用默认 640x480");
    return;
  }

  const preferred = preferredFormatIndex(formats);
  const options = formats.map((item, index) => {
    const option = document.createElement("option");
    option.value = String(item.id || "");
    option.textContent = String(item.label || option.value || "camera format");
    option.dataset.pixelFormat = String(item.pixel_format || "yuyv2rgb");
    option.dataset.width = String(item.image_width || 640);
    option.dataset.height = String(item.image_height || 480);
    option.dataset.framerate = String(item.framerate || 30);
    option.selected = index === preferred;
    return option;
  });
  els.cameraFormatSelect.replaceChildren(...options);
}

function preferredFormatIndex(formats) {
  const yuyv480 = formats.findIndex((item) => (
    item.pixel_format === "yuyv2rgb"
    && Number(item.image_width) === 640
    && Number(item.image_height) === 480
    && Number(item.framerate) >= 30
  ));
  if (yuyv480 >= 0) {
    return yuyv480;
  }

  const mjpeg720 = formats.findIndex((item) => (
    item.pixel_format === "mjpeg2rgb"
    && Number(item.image_width) === 1280
    && Number(item.image_height) === 720
    && Number(item.framerate) >= 30
  ));
  return mjpeg720 >= 0 ? mjpeg720 : 0;
}

function renderExposureOptions(exposure) {
  state.exposureOptions = exposure || {};
  const autoSupported = Boolean(exposure.auto_supported);
  const manualSupported = Boolean(exposure.manual_supported);
  const info = exposure.exposure_time_absolute || {};
  const reference = Math.max(1, Number(info.reference || info.default || 166));
  els.exposureTimeInput.min = String(Math.max(1, Number(info.min || 1)));
  els.exposureTimeInput.max = String(Math.max(1, Number(info.max || 100000)));
  els.exposureTimeInput.step = String(Math.max(1, Number(info.step || 1)));
  els.exposureTimeInput.value = String(reference);

  els.autoExposureInput.disabled = !autoSupported;
  if (autoSupported) {
    els.autoExposureInput.checked = true;
  } else if (manualSupported) {
    els.autoExposureInput.checked = false;
  }

  if (!autoSupported && !manualSupported) {
    els.exposureReference.textContent = "此摄像头未报告曝光控制";
  } else if (!manualSupported) {
    els.exposureReference.textContent = "此摄像头未报告手动曝光时间控制";
  } else {
    els.exposureReference.textContent = `参考值：${reference}，范围 ${els.exposureTimeInput.min}-${els.exposureTimeInput.max}`;
  }
  updateExposureUI();
}

function updateExposureUI() {
  const exposure = state.exposureOptions || {};
  const manualSupported = exposure.manual_supported !== false;
  const manual = !els.autoExposureInput.checked && manualSupported;
  els.exposureTimeInput.disabled = !manual;
  els.exposureTimeField.classList.toggle("disabled-field", !manual);
}

async function startDynamicRange() {
  const config = currentConfig();
  if (config.dark_threshold >= config.sat_threshold) {
    setError("过暗阈值必须小于过曝阈值。");
    return;
  }

  setBusy(true);
  try {
    state.lastSavePath = "";
    state.lastImageSavePath = "";
    state.allowStatusRoiSync = true;
    const status = await requestJson("/api/dynamic_range/start", {
      method: "POST",
      body: JSON.stringify(config),
    });
    updateStream(true);
    updateStatus(status);
  } catch (error) {
    setError(error.message);
  } finally {
    setBusy(false);
  }
}

async function saveDynamicRangeResult() {
  setSaving(true);
  try {
    const result = await requestJson("/api/resultsnew/save", {
      method: "POST",
      body: JSON.stringify({ metric: "dynamic_range" }),
    });
    state.lastSavePath = result.path || "";
    state.lastImageSavePath = "";
    els.bridgeNote.textContent = state.lastSavePath
      ? `当前测试数据已保存：${state.lastSavePath}`
      : "当前测试数据已保存。";
  } catch (error) {
    setError(error.message);
  } finally {
    setSaving(false);
  }
}

async function saveTestImage() {
  setSavingImage(true);
  try {
    const result = await requestJson("/api/test_image/save", {
      method: "POST",
      body: JSON.stringify({ metric: "dynamic_range" }),
    });
    state.lastImageSavePath = result.path || "";
    state.lastSavePath = "";
    els.bridgeNote.textContent = state.lastImageSavePath
      ? `测试图片已保存：${state.lastImageSavePath}`
      : "测试图片已保存。";
  } catch (error) {
    setError(error.message);
  } finally {
    setSavingImage(false);
  }
}

async function stopDynamicRange() {
  setBusy(true);
  try {
    const status = await requestJson("/api/dynamic_range/stop", {
      method: "POST",
      body: "{}",
    });
    updateStatus(status);
  } catch (error) {
    setError(error.message);
  } finally {
    setBusy(false);
  }
}

async function restartDynamicRange() {
  const config = currentConfig();
  if (config.dark_threshold >= config.sat_threshold) {
    setError("过暗阈值必须小于过曝阈值。");
    return;
  }

  setBusy(true);
  try {
    state.lastSavePath = "";
    state.lastImageSavePath = "";
    state.allowStatusRoiSync = true;
    await requestJson("/api/dynamic_range/stop", {
      method: "POST",
      body: "{}",
    });
    await sleep(700);
    const status = await requestJson("/api/dynamic_range/start", {
      method: "POST",
      body: JSON.stringify(config),
    });
    updateStream(true);
    updateStatus(status);
  } catch (error) {
    setError(error.message);
  } finally {
    setBusy(false);
  }
}

async function pollStatus() {
  try {
    const status = await requestJson("/api/dynamic_range/status");
    updateStatus(status);
    updateStream();
  } catch (error) {
    els.bridgeNote.textContent = "本地服务未连接。";
    els.statusPill.textContent = "发生错误";
    els.statusPill.className = "status-pill bad";
  }
}

function updateStatus(status) {
  state.lastStatus = status;
  const noteStatusText = status.status || "";
  const hasError = status.error_message && noteStatusText === "发生错误";
  if (hasError) {
    els.bridgeNote.textContent = formatUserError(status.error_message);
  } else if (state.lastSavePath) {
    els.bridgeNote.textContent = `当前测试数据已保存：${state.lastSavePath}`;
  } else if (state.lastImageSavePath) {
    els.bridgeNote.textContent = `测试图片已保存：${state.lastImageSavePath}`;
  } else if (status.error_message) {
    els.bridgeNote.textContent = formatUserError(status.error_message);
  } else {
    els.bridgeNote.textContent = "本地服务已连接，可以开始动态范围测试。";
  }

  const local = currentConfig();
  const hasTestConfig = Boolean(
    status.running
    || status.result
    || status.started_sec
    || status.finished_sec
    || (status.config && Object.keys(status.config).length > 0)
  );
  const target = Number((hasTestConfig ? status.sample_count : local.sample_count) || 30);
  const progress = Number(status.progress_count || 0);
  const ratio = Math.max(0, Math.min(1, Number(status.progress_ratio || 0)));
  const result = status.result || {};
  const statusText = status.status || "未开始";
  const scene = hasTestConfig
    ? status.scene || result.scene || local.scene
    : local.scene;
  const roiMode = normalizeRoiMode(
    status.roi_mode
    || result.roi_mode
    || (status.config && status.config.roi_mode)
  );
  if (!state.drag && state.allowStatusRoiSync && hasTestConfig && roiMode) {
    state.roiMode = roiMode;
  }

  updateImageSize(status);
  if (
    !state.drag
    && status.roi
    && hasTestConfig
    && state.allowStatusRoiSync
  ) {
    setRoi({
      x: status.roi.roi_x,
      y: status.roi.roi_y,
      w: status.roi.roi_w,
      h: status.roi.roi_h,
    });
  }

  const pSat = status.p_sat ?? result.p_sat;
  const pDark = status.p_dark ?? result.p_dark;
  const texture = status.texture ?? result.texture;
  const minGray = status.min_gray ?? result.min_gray;
  const minChannel = status.min_channel ?? result.min_channel;
  const maxGray = status.max_gray ?? result.max_gray;
  const maxChannel = status.max_channel ?? result.max_channel;
  const satThreshold = status.sat_threshold ?? result.sat_threshold ?? local.sat_threshold;
  const darkThreshold = status.dark_threshold ?? result.dark_threshold ?? local.dark_threshold;
  const saturationBasis = status.saturation_basis ?? result.saturation_basis;
  const darkBasis = status.dark_basis ?? result.dark_basis;

  els.progressText.textContent = `${progress} / ${target}`;
  els.progressFill.style.width = `${ratio * 100}%`;
  els.sceneText.textContent = scene;
  els.pSatText.textContent = formatPercent(pSat);
  els.pDarkText.textContent = formatPercent(pDark);
  els.minChannelText.textContent = formatInteger(minChannel);
  els.maxChannelText.textContent = formatInteger(maxChannel);
  els.textureText.textContent = formatNumber(texture, 2);
  els.resultPSat.textContent = formatPercent(pSat);
  els.resultPDark.textContent = formatPercent(pDark);
  els.resultTexture.textContent = formatNumber(texture, 2);
  els.resultMinGray.textContent = formatInteger(minGray);
  els.resultMaxChannel.textContent = formatInteger(maxChannel);
  els.resultScene.textContent = scene;
  els.resultRoi.textContent = roiText(state.roi, state.roiMode);
  els.resultFrames.textContent = `${progress} / ${target}`;
  els.resultPSatRow.textContent = formatPercent(pSat);
  els.resultPDarkRow.textContent = formatPercent(pDark);
  els.resultTextureRow.textContent = formatNumber(texture, 2);
  els.resultMinStats.textContent = `灰度 ${formatInteger(minGray)} / 通道 ${formatInteger(minChannel)}`;
  els.resultMaxStats.textContent = `灰度 ${formatInteger(maxGray)} / 通道 ${formatInteger(maxChannel)}`;
  els.resultThresholds.textContent = `过曝 >= ${formatInteger(satThreshold)}，过暗 <= ${formatInteger(darkThreshold)}`;
  els.resultBasis.textContent = formatBasis(saturationBasis, darkBasis);
  els.resultStatus.textContent = statusText;
  els.resultPath.textContent = status.result_path
    ? `结果文件：${status.result_path}`
    : "结果文件：--";

  updateSamples(status.samples || [], status.samples_total || 0);
  updateStatusPill(statusText);
  updateButtons(status);
  updatePlaceholder(status);
  updateRoiModeUI();
  updateRoiBox();
}

function updateImageSize(status) {
  const info = status.camera || {};
  const width = Number(info.width || els.liveImage.naturalWidth || state.imageWidth);
  const height = Number(info.height || els.liveImage.naturalHeight || state.imageHeight);
  if (Number.isFinite(width) && width > 0) {
    state.imageWidth = width;
  }
  if (Number.isFinite(height) && height > 0) {
    state.imageHeight = height;
  }

  if (state.roiMode === "full") {
    applyFullRoi();
  } else {
    setRoi(state.roi, false);
  }
}

function updateSamples(samples, total) {
  const count = Number(total || samples.length || 0);
  els.samplesHint.textContent = count > 0
    ? `保留 ${count} 帧，表格显示最近 ${samples.length} 帧`
    : "暂无样本";

  if (!samples.length) {
    els.sampleRows.innerHTML = '<tr><td colspan="7">暂无样本</td></tr>';
    return;
  }

  els.sampleRows.innerHTML = samples
    .slice()
    .reverse()
    .map((sample) => `
      <tr>
        <td>${sample.frame_index ?? "--"}</td>
        <td>${escapeHtml(sample.scene || "--")}</td>
        <td>${formatPercent(sample.p_sat)}</td>
        <td>${formatPercent(sample.p_dark)}</td>
        <td>${formatInteger(sample.min_channel ?? sample.min_gray)}</td>
        <td>${formatInteger(sample.max_channel ?? sample.max_gray)}</td>
        <td>${formatNumber(sample.texture, 2)}</td>
      </tr>
    `)
    .join("");
}

function updateStatusPill(statusText) {
  els.statusPill.textContent = statusText;
  if (statusText === "采集中" || statusText === "正在采集") {
    els.statusPill.className = "status-pill running";
  } else if (statusText === "测试完成" || statusText === "已完成") {
    els.statusPill.className = "status-pill done";
  } else if (statusText === "发生错误") {
    els.statusPill.className = "status-pill bad";
  } else {
    els.statusPill.className = "status-pill";
  }
}

function updateButtons(status) {
  const running = Boolean(status.running);
  els.startBtn.disabled = state.busy || running;
  els.stopBtn.disabled = state.busy || !running;
  els.restartBtn.disabled = state.busy;
  els.saveResultBtn.disabled = state.saving;
  els.saveTestImageBtn.disabled = state.savingImage;
}

function updatePlaceholder(status) {
  const imageInfo = state.stream === "overlay" ? status.overlay : status.camera;
  const hasImage = state.stream === "overlay"
    ? Boolean(imageInfo && imageInfo.received_sec)
    : hasFreshImage(imageInfo);
  els.imagePlaceholder.classList.toggle("hidden", Boolean(hasImage));
}

function updateStream(force = false) {
  const baseSrc = state.stream === "overlay"
    ? "/stream/dynamic_range_overlay.mjpg"
    : "/stream/camera.mjpg";
  const currentBase = state.streamSrc.split("?")[0];
  if (force || currentBase !== baseSrc) {
    const nextSrc = force ? `${baseSrc}?t=${Date.now()}` : baseSrc;
    state.streamSrc = nextSrc;
    els.liveImage.src = nextSrc;
  }
}

function setStream(stream) {
  state.stream = stream === "overlay" ? "overlay" : "camera";
  els.tabButtons.forEach((button) => {
    button.classList.toggle("active", button.dataset.stream === state.stream);
  });
  els.roiLayer.classList.toggle("hidden", state.stream !== "camera");
  updateStream();
  if (state.lastStatus) {
    updatePlaceholder(state.lastStatus);
  }
  updateRoiBox();
}

function setBusy(isBusy) {
  state.busy = isBusy;
  els.startBtn.classList.toggle("busy", isBusy);
  els.stopBtn.classList.toggle("busy", isBusy);
  els.restartBtn.classList.toggle("busy", isBusy);
  updateButtons(state.lastStatus || {});
}

function setSaving(isSaving) {
  state.saving = isSaving;
  els.saveResultBtn.classList.toggle("busy", isSaving);
  updateButtons(state.lastStatus || {});
}

function setSavingImage(isSaving) {
  state.savingImage = isSaving;
  els.saveTestImageBtn.classList.toggle("busy", isSaving);
  updateButtons(state.lastStatus || {});
}

function setError(message) {
  els.bridgeNote.textContent = formatUserError(message) || "发生错误。";
  els.statusPill.textContent = "发生错误";
  els.statusPill.className = "status-pill bad";
}

function normalizeRoiMode(mode) {
  const value = String(mode || "").trim().toLowerCase();
  if (value === "full" || value === "manual") {
    return value;
  }
  return "";
}

function roiModeLabel(mode = state.roiMode) {
  return mode === "full" ? "整张图像 ROI" : "手动 ROI";
}

function roiText(roi, mode = state.roiMode) {
  return `${roiModeLabel(mode)}：roi_x=${Math.round(Number(roi.x) || 0)}，roi_y=${Math.round(Number(roi.y) || 0)}，roi_w=${Math.round(Number(roi.w) || 0)}，roi_h=${Math.round(Number(roi.h) || 0)}`;
}

function readRoiInputs() {
  state.allowStatusRoiSync = false;
  if (state.roiMode === "full") {
    applyFullRoi();
    return;
  }
  setRoi({
    x: numberValue(els.roiXInput, state.roi.x),
    y: numberValue(els.roiYInput, state.roi.y),
    w: numberValue(els.roiWInput, state.roi.w),
    h: numberValue(els.roiHInput, state.roi.h),
  });
}

function syncRoiInputs() {
  els.roiXInput.value = String(state.roi.x);
  els.roiYInput.value = String(state.roi.y);
  els.roiWInput.value = String(state.roi.w);
  els.roiHInput.value = String(state.roi.h);
}

function setRoi(roi, syncInputs = true) {
  state.roi = clampRoi({
    x: Number(roi.x),
    y: Number(roi.y),
    w: Number(roi.w),
    h: Number(roi.h),
  });
  if (syncInputs) {
    syncRoiInputs();
  }
  updateRoiBox();
}

function applyFullRoi(syncInputs = true) {
  setRoi({
    x: 0,
    y: 0,
    w: Math.max(1, Math.round(state.imageWidth || 640)),
    h: Math.max(1, Math.round(state.imageHeight || 480)),
  }, syncInputs);
}

function applyDefaultManualRoi() {
  const width = Math.max(1, Math.round(state.imageWidth || 640));
  const height = Math.max(1, Math.round(state.imageHeight || 480));
  const w = Math.max(16, Math.round(width * 0.5));
  const h = Math.max(16, Math.round(height * 0.5));
  setRoi({
    x: Math.round((width - w) / 2),
    y: Math.round((height - h) / 2),
    w,
    h,
  });
}

function clampRoi(roi) {
  const width = Math.max(1, Math.round(state.imageWidth || 640));
  const height = Math.max(1, Math.round(state.imageHeight || 480));
  const minSize = 16;
  let w = Math.max(minSize, Math.round(Number.isFinite(roi.w) ? roi.w : 320));
  let h = Math.max(minSize, Math.round(Number.isFinite(roi.h) ? roi.h : 240));
  w = Math.min(w, width);
  h = Math.min(h, height);
  let x = Math.round(Number.isFinite(roi.x) ? roi.x : 0);
  let y = Math.round(Number.isFinite(roi.y) ? roi.y : 0);
  x = Math.max(0, Math.min(width - w, x));
  y = Math.max(0, Math.min(height - h, y));
  return { x, y, w, h };
}

function imageMetrics() {
  const stageRect = els.imageStage.getBoundingClientRect();
  const imageWidth = Math.max(1, Number(state.imageWidth || 640));
  const imageHeight = Math.max(1, Number(state.imageHeight || 480));
  const stageRatio = stageRect.width / Math.max(1, stageRect.height);
  const imageRatio = imageWidth / imageHeight;
  let displayWidth = stageRect.width;
  let displayHeight = stageRect.height;
  let offsetX = 0;
  let offsetY = 0;

  if (stageRatio > imageRatio) {
    displayHeight = stageRect.height;
    displayWidth = displayHeight * imageRatio;
    offsetX = (stageRect.width - displayWidth) / 2;
  } else {
    displayWidth = stageRect.width;
    displayHeight = displayWidth / imageRatio;
    offsetY = (stageRect.height - displayHeight) / 2;
  }

  return {
    offsetX,
    offsetY,
    scaleX: displayWidth / imageWidth,
    scaleY: displayHeight / imageHeight,
  };
}

function updateRoiBox() {
  if (state.stream !== "camera") {
    return;
  }
  const metrics = imageMetrics();
  els.roiBox.style.left = `${metrics.offsetX + state.roi.x * metrics.scaleX}px`;
  els.roiBox.style.top = `${metrics.offsetY + state.roi.y * metrics.scaleY}px`;
  els.roiBox.style.width = `${state.roi.w * metrics.scaleX}px`;
  els.roiBox.style.height = `${state.roi.h * metrics.scaleY}px`;
}

function updateRoiModeUI() {
  els.roiModeSelect.value = state.roiMode;
  const full = state.roiMode === "full";
  els.roiBox.classList.toggle("locked", full);
  [els.roiXInput, els.roiYInput, els.roiWInput, els.roiHInput].forEach((input) => {
    input.disabled = full;
  });
}

function setRoiMode(mode) {
  const nextMode = mode === "manual" ? "manual" : "full";
  if (nextMode === state.roiMode) {
    updateRoiModeUI();
    return;
  }
  state.allowStatusRoiSync = false;
  state.roiMode = nextMode;
  if (state.roiMode === "full") {
    applyFullRoi();
  } else {
    applyDefaultManualRoi();
  }
  updateRoiModeUI();
  updateRoiBox();
}

function startRoiDrag(event) {
  if (state.stream !== "camera" || state.roiMode !== "manual") {
    return;
  }
  event.preventDefault();
  state.allowStatusRoiSync = false;
  const metrics = imageMetrics();
  state.drag = {
    handle: event.target.dataset.handle || "move",
    startX: event.clientX,
    startY: event.clientY,
    roi: { ...state.roi },
    scaleX: metrics.scaleX || 1,
    scaleY: metrics.scaleY || 1,
  };
  try {
    els.roiBox.setPointerCapture(event.pointerId);
  } catch (error) {
    // Window-level handlers continue the drag if pointer capture is unavailable.
  }
}

function moveRoiDrag(event) {
  if (!state.drag) {
    return;
  }
  const dx = (event.clientX - state.drag.startX) / state.drag.scaleX;
  const dy = (event.clientY - state.drag.startY) / state.drag.scaleY;
  const next = resizeRoi(state.drag.roi, state.drag.handle, dx, dy);
  setRoi(next);
}

function endRoiDrag() {
  state.drag = null;
}

function resizeRoi(start, handle, dx, dy) {
  const next = { ...start };
  if (handle === "move") {
    next.x = start.x + dx;
    next.y = start.y + dy;
    return next;
  }
  if (handle.includes("w")) {
    next.x = start.x + dx;
    next.w = start.w - dx;
  }
  if (handle.includes("e")) {
    next.w = start.w + dx;
  }
  if (handle.includes("n")) {
    next.y = start.y + dy;
    next.h = start.h - dy;
  }
  if (handle.includes("s")) {
    next.h = start.h + dy;
  }
  return next;
}

function bindEvents() {
  els.startBtn.addEventListener("click", startDynamicRange);
  els.saveResultBtn.addEventListener("click", saveDynamicRangeResult);
  els.saveTestImageBtn.addEventListener("click", saveTestImage);
  els.stopBtn.addEventListener("click", stopDynamicRange);
  els.restartBtn.addEventListener("click", restartDynamicRange);
  els.refreshCameraOptionsBtn.addEventListener("click", loadCameraOptions);
  els.videoDeviceInput.addEventListener("change", loadCameraOptions);
  els.videoDeviceInput.addEventListener("blur", loadCameraOptions);
  els.autoExposureInput.addEventListener("change", updateExposureUI);
  els.roiModeSelect.addEventListener("change", () => setRoiMode(els.roiModeSelect.value));
  [els.roiXInput, els.roiYInput, els.roiWInput, els.roiHInput].forEach((input) => {
    input.addEventListener("input", readRoiInputs);
    input.addEventListener("change", readRoiInputs);
  });
  els.tabButtons.forEach((button) => {
    button.addEventListener("click", () => setStream(button.dataset.stream));
  });
  els.liveImage.addEventListener("load", () => {
    if (els.liveImage.naturalWidth > 0) {
      state.imageWidth = els.liveImage.naturalWidth;
      state.imageHeight = els.liveImage.naturalHeight;
      if (state.roiMode === "full") {
        applyFullRoi();
      } else {
        setRoi(state.roi);
      }
    }
  });
  els.liveImage.addEventListener("error", () => {
    els.imagePlaceholder.classList.remove("hidden");
  });
  els.roiBox.addEventListener("pointerdown", startRoiDrag);
  window.addEventListener("pointermove", moveRoiDrag);
  window.addEventListener("pointerup", endRoiDrag);
  window.addEventListener("pointercancel", endRoiDrag);
  window.addEventListener("resize", updateRoiBox);
  window.addEventListener("beforeunload", () => {
    if (state.statusTimer) {
      window.clearInterval(state.statusTimer);
    }
  });
}

function init() {
  bindEvents();
  loadCameraOptions();
  applyFullRoi();
  updateRoiModeUI();
  updateRoiBox();
  updateStream();
  pollStatus();
  state.statusTimer = window.setInterval(pollStatus, 700);
}

init();
