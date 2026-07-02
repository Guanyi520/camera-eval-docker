const state = {
  statusTimer: null,
  stream: "camera",
  streamSrc: "",
  lastStatus: null,
  cameraOptions: null,
  exposureOptions: null,
  imageWidth: 640,
  imageHeight: 480,
  roi: { x: 160, y: 120, w: 320, h: 240 },
  roiMode: "center",
  allowStatusRoiSync: true,
  drag: null,
  busy: false,
  saving: false,
  savingImage: false,
  lastSavePath: "",
  lastImageSavePath: "",
};

const els = {
  bridgeNote: document.querySelector("#snrBridgeNote"),
  startBtn: document.querySelector("#snrStartBtn"),
  saveResultBtn: document.querySelector("#snrSaveResultBtn"),
  saveTestImageBtn: document.querySelector("#snrSaveTestImageBtn"),
  stopBtn: document.querySelector("#snrStopBtn"),
  restartBtn: document.querySelector("#snrRestartBtn"),
  statusPill: document.querySelector("#snrStatusPill"),
  liveImage: document.querySelector("#snrLiveImage"),
  imageStage: document.querySelector("#snrImageStage"),
  imagePlaceholder: document.querySelector("#snrImagePlaceholder"),
  tabButtons: document.querySelectorAll(".tab-button"),
  roiLayer: document.querySelector("#snrRoiLayer"),
  roiBox: document.querySelector("#snrRoiBox"),
  progressFill: document.querySelector("#snrProgressFill"),
  progressText: document.querySelector("#snrProgressText"),
  distanceText: document.querySelector("#snrDistanceText"),
  luxText: document.querySelector("#snrLuxText"),
  resultText: document.querySelector("#snrResultText"),
  resultDistance: document.querySelector("#snrResultDistance"),
  resultLux: document.querySelector("#snrResultLux"),
  resultValue: document.querySelector("#snrResultValue"),
  resultSnr: document.querySelector("#snrResultSnr"),
  resultEnvironment: document.querySelector("#snrResultEnvironment"),
  resultProgress: document.querySelector("#snrResultProgress"),
  resultMethod: document.querySelector("#snrResultMethod"),
  resultRoi: document.querySelector("#snrResultRoi"),
  resultStatus: document.querySelector("#snrResultStatus"),
  resultPath: document.querySelector("#snrResultPath"),
  imageTopicInput: document.querySelector("#snrImageTopicInput"),
  sampleCountInput: document.querySelector("#snrSampleCountInput"),
  distanceInput: document.querySelector("#snrDistanceInput"),
  luxInput: document.querySelector("#snrLuxInput"),
  roiModeSelect: document.querySelector("#snrRoiModeSelect"),
  roiXInput: document.querySelector("#snrRoiXInput"),
  roiYInput: document.querySelector("#snrRoiYInput"),
  roiWInput: document.querySelector("#snrRoiWInput"),
  roiHInput: document.querySelector("#snrRoiHInput"),
  startCameraInput: document.querySelector("#snrStartCameraInput"),
  videoDeviceInput: document.querySelector("#snrVideoDeviceInput"),
  cameraFormatSelect: document.querySelector("#snrCameraFormatSelect"),
  refreshCameraOptionsBtn: document.querySelector("#snrRefreshCameraOptionsBtn"),
  autoExposureInput: document.querySelector("#snrAutoExposureInput"),
  exposureTimeField: document.querySelector("#snrExposureTimeField"),
  exposureTimeInput: document.querySelector("#snrExposureTimeInput"),
  exposureReference: document.querySelector("#snrExposureReference"),
};

function numberValue(input, fallback) {
  const value = Number(input.value);
  return Number.isFinite(value) ? Math.round(value) : fallback;
}

function floatValue(input, fallback) {
  const value = Number(input.value);
  return Number.isFinite(value) ? value : fallback;
}

function normalizeImageSource(value) {
  const source = String(value || "").trim();
  if (!source || source === "默认图像流") {
    return "/image_raw";
  }
  return source.startsWith("/") ? source : `/${source}`;
}

function formatDistance(value) {
  const text = String(value || "").trim();
  return text || "1.0 m";
}

function currentConfig() {
  const cameraFormat = selectedCameraFormat();
  return {
    image_topic: normalizeImageSource(els.imageTopicInput.value),
    sample_count: Math.max(2, numberValue(els.sampleCountInput, 30)),
    test_distance: formatDistance(els.distanceInput.value),
    ambient_lux: Math.max(0, floatValue(els.luxInput, 0)),
    roi_mode: state.roiMode,
    roi_x: state.roi.x,
    roi_y: state.roi.y,
    roi_w: state.roi.w,
    roi_h: state.roi.h,
    start_camera: els.startCameraInput.checked,
    video_device: els.videoDeviceInput.value.trim() || "/dev/video0",
    pixel_format: cameraFormat.pixel_format,
    image_width: cameraFormat.image_width,
    image_height: cameraFormat.image_height,
    framerate: cameraFormat.framerate,
    auto_exposure: els.autoExposureInput.checked,
    exposure_time_absolute: Math.max(1, numberValue(els.exposureTimeInput, 166)),
    show_window: false,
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

function formatNumber(value, digits = 3) {
  if (value === null || value === undefined || Number.isNaN(Number(value))) {
    return "--";
  }
  return Number(value).toFixed(digits);
}

function formatSnr(value) {
  const text = formatNumber(value, 3);
  return text === "--" ? "-- dB" : `${text} dB`;
}

function formatLux(value) {
  const text = formatNumber(value, 1);
  return text === "--" ? "-- lux" : `${text} lux`;
}

function formatResultSource(source) {
  if (source === "single_frame_spatial_average") {
    return "单帧空间 SNR 平均";
  }
  return source ? String(source) : "单帧空间 SNR 平均";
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
    .replaceAll("ambient_lux", "当前照度")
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

async function startSnr() {
  setBusy(true);
  try {
    state.lastSavePath = "";
    state.lastImageSavePath = "";
    state.allowStatusRoiSync = true;
    const status = await requestJson("/api/snr/start", {
      method: "POST",
      body: JSON.stringify(currentConfig()),
    });
    updateStream();
    updateStatus(status);
  } catch (error) {
    setError(error.message);
  } finally {
    setBusy(false);
  }
}

async function saveSnrResult() {
  setSaving(true);
  try {
    const result = await requestJson("/api/resultsnew/save", {
      method: "POST",
      body: JSON.stringify({ metric: "snr" }),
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
      body: JSON.stringify({ metric: "snr" }),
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

async function stopSnr() {
  setBusy(true);
  try {
    const status = await requestJson("/api/snr/stop", {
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

async function restartSnr() {
  await startSnr();
}

async function pollStatus() {
  try {
    const status = await requestJson("/api/snr/status");
    updateStatus(status);
    updateStream();
  } catch (error) {
    els.bridgeNote.textContent = "本地服务未连接。";
    els.statusPill.textContent = "测试失败";
    els.statusPill.className = "status-pill bad";
  }
}

function updateStatus(status) {
  state.lastStatus = status;
  const noteStatusText = status.status || "";
  const hasError = (
    status.error_message
    && (noteStatusText === "发生错误" || noteStatusText === "测试失败")
  );
  if (hasError) {
    els.bridgeNote.textContent = formatUserError(status.error_message);
  } else if (state.lastSavePath) {
    els.bridgeNote.textContent = `当前测试数据已保存：${state.lastSavePath}`;
  } else if (state.lastImageSavePath) {
    els.bridgeNote.textContent = `测试图片已保存：${state.lastImageSavePath}`;
  } else if (status.error_message) {
    els.bridgeNote.textContent = formatUserError(status.error_message);
  } else {
    els.bridgeNote.textContent = "本地服务已连接，可以开始信噪比测试。";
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
  const serverRoiMode = normalizeRoiMode(
    status.roi_mode
    || result.roi_mode
    || (status.config && status.config.roi_mode)
  );
  if (
    !state.drag
    && state.allowStatusRoiSync
    && hasTestConfig
    && serverRoiMode
  ) {
    state.roiMode = serverRoiMode;
  }
  updateImageSize(status);

  const snrDb = status.snr_db ?? result.snr_db;
  const distance = hasTestConfig
    ? status.test_distance || local.test_distance || "1.0 m"
    : local.test_distance || "1.0 m";
  const lux = hasTestConfig
    ? status.ambient_lux ?? local.ambient_lux ?? 0
    : local.ambient_lux ?? 0;
  const statusText = status.status || "未开始";
  const displayRoiMode = hasTestConfig
    ? serverRoiMode || state.roiMode
    : state.roiMode;

  if (
    !state.drag
    && status.roi
    && (status.running || (result.snr_db !== undefined && state.allowStatusRoiSync))
  ) {
    setRoi({
      x: status.roi.roi_x,
      y: status.roi.roi_y,
      w: status.roi.roi_w,
      h: status.roi.roi_h,
    });
  }

  els.progressText.textContent = `${progress} / ${target}`;
  els.progressFill.style.width = `${ratio * 100}%`;
  els.distanceText.textContent = distance;
  els.luxText.textContent = formatLux(lux);
  els.resultText.textContent = formatNumber(snrDb, 3);
  els.resultDistance.textContent = distance;
  els.resultLux.textContent = formatLux(lux);
  els.resultValue.textContent = formatSnr(snrDb);
  els.resultSnr.textContent = formatSnr(snrDb);
  els.resultEnvironment.textContent = `${distance} / ${formatLux(lux)}`;
  els.resultProgress.textContent = `${progress} / ${target}`;
  els.resultMethod.textContent = formatResultSource(result.result_source);
  els.resultRoi.textContent = roiText(
    state.roi,
    displayRoiMode,
    result.node_roi_mode
  );
  els.resultStatus.textContent = statusText;
  els.resultPath.textContent = status.result_path
    ? `结果文件：${status.result_path}`
    : "结果文件：--";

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
  if (state.roiMode === "center" && !state.drag) {
    applyCenterRoi();
  } else {
    setRoi(state.roi, false);
  }
}

function updateStatusPill(statusText) {
  els.statusPill.textContent = statusText;
  if (statusText === "采集中" || statusText === "正在采集") {
    els.statusPill.className = "status-pill running";
  } else if (statusText === "已完成") {
    els.statusPill.className = "status-pill done";
  } else if (statusText === "测试失败" || statusText === "发生错误") {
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
  els.restartBtn.textContent = running ? "重新开始采集" : "重新测试";
  els.restartBtn.title = running
    ? "停止当前信噪比采集并立即重新开始"
    : "使用当前参数重新进行信噪比测试";
}

function updatePlaceholder(status) {
  const hasImage = status.camera && status.camera.received_sec;
  els.imagePlaceholder.classList.toggle("hidden", Boolean(hasImage));
}

function updateStream() {
  const nextSrc = "/stream/camera.mjpg";
  if (state.streamSrc !== nextSrc) {
    state.streamSrc = nextSrc;
    els.liveImage.src = nextSrc;
  }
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
  els.statusPill.textContent = "测试失败";
  els.statusPill.className = "status-pill bad";
}

function normalizeRoiMode(mode) {
  const value = String(mode || "").trim().toLowerCase();
  if (value === "center" || value === "manual") {
    return value;
  }
  return "";
}

function roiModeLabel(mode = state.roiMode, nodeMode = "") {
  if (mode === "center") {
    return nodeMode === "manual"
      ? "中心区域 ROI（按坐标传入）"
      : "中心区域 ROI";
  }
  return "手动 ROI";
}

function roiText(roi, mode = state.roiMode, nodeMode = "") {
  return `${roiModeLabel(mode, nodeMode)}：roi_x=${roi.x}，roi_y=${roi.y}，roi_w=${roi.w}，roi_h=${roi.h}`;
}

function readRoiInputs() {
  state.allowStatusRoiSync = false;
  if (state.roiMode === "center") {
    applyCenterRoi();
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

function applyCenterRoi(syncInputs = true) {
  const width = Math.max(1, Math.round(state.imageWidth || 640));
  const height = Math.max(1, Math.round(state.imageHeight || 480));
  const w = Math.min(width, Math.max(16, numberValue(els.roiWInput, state.roi.w)));
  const h = Math.min(height, Math.max(16, numberValue(els.roiHInput, state.roi.h)));
  setRoi({
    x: Math.round((width - w) / 2),
    y: Math.round((height - h) / 2),
    w,
    h,
  }, syncInputs);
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
  const metrics = imageMetrics();
  els.roiBox.style.left = `${metrics.offsetX + state.roi.x * metrics.scaleX}px`;
  els.roiBox.style.top = `${metrics.offsetY + state.roi.y * metrics.scaleY}px`;
  els.roiBox.style.width = `${state.roi.w * metrics.scaleX}px`;
  els.roiBox.style.height = `${state.roi.h * metrics.scaleY}px`;
}

function updateRoiModeUI() {
  els.roiModeSelect.value = state.roiMode;
  const center = state.roiMode === "center";
  els.roiXInput.disabled = center;
  els.roiYInput.disabled = center;
}

function setRoiMode(mode) {
  state.roiMode = mode === "center" ? "center" : "manual";
  if (state.roiMode === "center") {
    applyCenterRoi();
  }
  updateRoiModeUI();
  updateRoiBox();
}

function startRoiDrag(event) {
  event.preventDefault();
  state.allowStatusRoiSync = false;
  if (state.roiMode === "center") {
    setRoiMode("manual");
  }
  const metrics = imageMetrics();
  state.drag = {
    handle: event.target.dataset.handle || "move",
    startX: event.clientX,
    startY: event.clientY,
    roi: { ...state.roi },
    scaleX: metrics.scaleX || 1,
    scaleY: metrics.scaleY || 1,
  };
  els.roiBox.setPointerCapture(event.pointerId);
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
  els.startBtn.addEventListener("click", startSnr);
  els.saveResultBtn.addEventListener("click", saveSnrResult);
  els.saveTestImageBtn.addEventListener("click", saveTestImage);
  els.stopBtn.addEventListener("click", stopSnr);
  els.restartBtn.addEventListener("click", restartSnr);
  els.refreshCameraOptionsBtn.addEventListener("click", loadCameraOptions);
  els.videoDeviceInput.addEventListener("change", loadCameraOptions);
  els.videoDeviceInput.addEventListener("blur", loadCameraOptions);
  els.autoExposureInput.addEventListener("change", updateExposureUI);
  els.roiModeSelect.addEventListener("change", () => {
    state.allowStatusRoiSync = false;
    setRoiMode(els.roiModeSelect.value);
  });
  [els.roiXInput, els.roiYInput, els.roiWInput, els.roiHInput].forEach((input) => {
    input.addEventListener("input", readRoiInputs);
    input.addEventListener("change", readRoiInputs);
  });
  [els.distanceInput, els.luxInput, els.sampleCountInput].forEach((input) => {
    input.addEventListener("input", () => updateStatus(state.lastStatus || {}));
    input.addEventListener("change", () => updateStatus(state.lastStatus || {}));
  });
  els.liveImage.addEventListener("load", () => {
    if (els.liveImage.naturalWidth > 0) {
      state.imageWidth = els.liveImage.naturalWidth;
      state.imageHeight = els.liveImage.naturalHeight;
      if (state.roiMode === "center") {
        applyCenterRoi();
      } else {
        setRoi(state.roi);
      }
    }
  });
  els.liveImage.addEventListener("error", () => {
    els.imagePlaceholder.classList.remove("hidden");
  });
  els.roiBox.addEventListener("pointerdown", startRoiDrag);
  els.roiBox.addEventListener("pointermove", moveRoiDrag);
  els.roiBox.addEventListener("pointerup", endRoiDrag);
  els.roiBox.addEventListener("pointercancel", endRoiDrag);
  window.addEventListener("resize", updateRoiBox);
}

function init() {
  bindEvents();
  loadCameraOptions();
  setRoiMode("center");
  syncRoiInputs();
  updateRoiBox();
  updateStream();
  pollStatus();
  state.statusTimer = window.setInterval(pollStatus, 700);
}

init();
