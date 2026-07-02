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
  roiTouched: false,
  drag: null,
  busy: false,
  saving: false,
  savingImage: false,
  lastSavePath: "",
  lastImageSavePath: "",
};

const LIVE_IMAGE_MAX_AGE_SEC = 3;

const els = {
  bridgeNote: document.querySelector("#sharpnessBridgeNote"),
  startBtn: document.querySelector("#sharpnessStartBtn"),
  saveResultBtn: document.querySelector("#sharpnessSaveResultBtn"),
  saveTestImageBtn: document.querySelector("#sharpnessSaveTestImageBtn"),
  stopBtn: document.querySelector("#sharpnessStopBtn"),
  restartBtn: document.querySelector("#sharpnessRestartBtn"),
  statusPill: document.querySelector("#sharpnessStatusPill"),
  liveImage: document.querySelector("#sharpnessLiveImage"),
  imageStage: document.querySelector("#sharpnessImageStage"),
  imagePlaceholder: document.querySelector("#sharpnessImagePlaceholder"),
  tabButtons: document.querySelectorAll(".tab-button"),
  roiLayer: document.querySelector("#sharpnessRoiLayer"),
  roiBox: document.querySelector("#sharpnessRoiBox"),
  progressFill: document.querySelector("#sharpnessProgressFill"),
  progressText: document.querySelector("#sharpnessProgressText"),
  distanceText: document.querySelector("#sharpnessDistanceText"),
  luxText: document.querySelector("#sharpnessLuxText"),
  resultText: document.querySelector("#sharpnessResultText"),
  doneText: document.querySelector("#sharpnessDoneText"),
  resultDistance: document.querySelector("#sharpnessResultDistance"),
  resultLux: document.querySelector("#sharpnessResultLux"),
  resultValue: document.querySelector("#sharpnessResultValue"),
  resultProgress: document.querySelector("#sharpnessResultProgress"),
  resultRoi: document.querySelector("#sharpnessResultRoi"),
  resultLuxRow: document.querySelector("#sharpnessResultLuxRow"),
  resultDone: document.querySelector("#sharpnessResultDone"),
  resultPath: document.querySelector("#sharpnessResultPath"),
  imageTopicInput: document.querySelector("#sharpnessImageTopicInput"),
  sampleCountInput: document.querySelector("#sharpnessSampleCountInput"),
  distanceInput: document.querySelector("#sharpnessDistanceInput"),
  ambientLuxInput: document.querySelector("#sharpnessAmbientLuxInput"),
  roiXInput: document.querySelector("#sharpnessRoiXInput"),
  roiYInput: document.querySelector("#sharpnessRoiYInput"),
  roiWInput: document.querySelector("#sharpnessRoiWInput"),
  roiHInput: document.querySelector("#sharpnessRoiHInput"),
  startCameraInput: document.querySelector("#sharpnessStartCameraInput"),
  videoDeviceInput: document.querySelector("#sharpnessVideoDeviceInput"),
  cameraFormatSelect: document.querySelector("#sharpnessCameraFormatSelect"),
  refreshCameraOptionsBtn: document.querySelector("#sharpnessRefreshCameraOptionsBtn"),
  autoExposureInput: document.querySelector("#sharpnessAutoExposureInput"),
  exposureTimeField: document.querySelector("#sharpnessExposureTimeField"),
  exposureTimeInput: document.querySelector("#sharpnessExposureTimeInput"),
  exposureReference: document.querySelector("#sharpnessExposureReference"),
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
    sample_count: Math.max(1, numberValue(els.sampleCountInput, 30)),
    test_distance: formatDistance(els.distanceInput.value),
    ambient_lux: Math.max(0, floatValue(els.ambientLuxInput, 0)),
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

function formatLux(value) {
  const number = Number(value);
  if (!Number.isFinite(number)) {
    return "0 lux";
  }
  const digits = Math.abs(number) >= 100 ? 0 : 1;
  return `${number.toFixed(digits)} lux`;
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

async function startSharpness() {
  setBusy(true);
  try {
    state.lastSavePath = "";
    state.lastImageSavePath = "";
    const config = currentConfig();
    const status = await requestJson("/api/mtf50/start", {
      method: "POST",
      body: JSON.stringify(config),
    });
    state.roiTouched = false;
    updateStream(true);
    updateStatus(status);
  } catch (error) {
    setError(error.message);
  } finally {
    setBusy(false);
  }
}

async function saveSharpnessResult() {
  setSaving(true);
  try {
    const result = await requestJson("/api/resultsnew/save", {
      method: "POST",
      body: JSON.stringify({ metric: "mtf50" }),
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
      body: JSON.stringify({ metric: "mtf50" }),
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

async function stopSharpness() {
  setBusy(true);
  try {
    const status = await requestJson("/api/mtf50/stop", {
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

async function restartSharpness() {
  await startSharpness();
}

async function pollStatus() {
  try {
    const status = await requestJson("/api/mtf50/status");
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
    els.bridgeNote.textContent = "本地服务已连接，可以开始 MTF50 测试。";
  }

  updateImageSize(status);

  const target = Number(status.sample_count || currentConfig().sample_count || 30);
  const progress = Number(status.progress_count || 0);
  const ratio = Math.max(0, Math.min(1, Number(status.progress_ratio || 0)));
  const result = status.result || {};
  const mtf50 = status.mtf50 ?? result.mtf50;
  const distance = status.test_distance || currentConfig().test_distance || "1.0 m";
  const done = status.status === "已完成" || mtf50 !== null && mtf50 !== undefined;
  const mtf50Std = result.mtf50_frame_std;
  const validSamples = Number(result.valid_samples ?? progress);

  const serverRoi = statusRoi(status.roi);
  if (
    !state.drag
    && !state.roiTouched
    && (
      status.running
      || result.mtf50 !== undefined
    )
    && serverRoi
  ) {
    setRoi(serverRoi);
  }

  els.progressText.textContent = `${progress} / ${target}`;
  els.progressFill.style.width = `${ratio * 100}%`;
  els.distanceText.textContent = distance;
  els.luxText.textContent = roiBriefText(
    state.roiTouched || !serverRoi ? state.roi : serverRoi
  );
  els.resultText.textContent = formatNumber(mtf50, 4);
  els.doneText.textContent = done ? "是" : "否";
  els.resultDistance.textContent = distance;
  els.resultLux.textContent = `${Number.isFinite(validSamples) ? validSamples : progress} / ${target}`;
  els.resultValue.textContent = formatNumber(mtf50, 4);
  els.resultProgress.textContent = `${progress} / ${target}`;
  els.resultRoi.textContent = roiText(
    state.roiTouched || !serverRoi ? state.roi : serverRoi
  );
  els.resultLuxRow.textContent = formatNumber(mtf50Std, 4);
  els.resultDone.textContent = done ? "是" : "否";
  els.resultPath.textContent = status.result_path
    ? `数据文件：${status.result_path}`
    : "数据文件：--";
  els.resultPath.hidden = !status.result_path;

  updateStatusPill(status.status || "未开始");
  updateButtons(status);
  updatePlaceholder(status);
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
  setRoi(state.roi, false);
}

function updateStatusPill(statusText) {
  els.statusPill.textContent = statusText;
  if (statusText === "采集中" || statusText === "正在采集") {
    els.statusPill.className = "status-pill running";
  } else if (statusText === "已完成") {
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
    : hasFreshCameraImage(imageInfo);
  els.imagePlaceholder.classList.toggle("hidden", Boolean(hasImage));
}

function hasFreshCameraImage(imageInfo) {
  const receivedSec = Number(imageInfo && imageInfo.received_sec);
  if (!Number.isFinite(receivedSec) || receivedSec <= 0) {
    return false;
  }
  const ageSec = Date.now() / 1000 - receivedSec;
  return ageSec >= 0 && ageSec <= LIVE_IMAGE_MAX_AGE_SEC;
}

function updateStream(force = false) {
  const nextSrc = state.stream === "overlay"
    ? "/stream/mtf50_overlay.mjpg"
    : "/stream/camera.mjpg";

  if (force || state.streamSrc !== nextSrc) {
    state.streamSrc = nextSrc;
    els.liveImage.src = `${nextSrc}?t=${Date.now()}`;
  }
}

function setStream(stream) {
  state.stream = stream;
  els.tabButtons.forEach((button) => {
    button.classList.toggle("active", button.dataset.stream === stream);
  });
  els.roiLayer.classList.toggle("hidden", stream !== "camera");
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

function roiText(roi) {
  return `左上角 (${roi.x}, ${roi.y})，尺寸 ${roi.w} x ${roi.h}`;
}

function roiBriefText(roi) {
  return `${roi.x},${roi.y} ${roi.w}x${roi.h}`;
}

function readRoiInputs() {
  setRoi({
    x: numberValue(els.roiXInput, state.roi.x),
    y: numberValue(els.roiYInput, state.roi.y),
    w: numberValue(els.roiWInput, state.roi.w),
    h: numberValue(els.roiHInput, state.roi.h),
  }, true, true);
}

function syncRoiInputs() {
  els.roiXInput.value = String(state.roi.x);
  els.roiYInput.value = String(state.roi.y);
  els.roiWInput.value = String(state.roi.w);
  els.roiHInput.value = String(state.roi.h);
}

function setRoi(roi, syncInputs = true, markTouched = false) {
  state.roi = clampRoi({
    x: Number(roi.x),
    y: Number(roi.y),
    w: Number(roi.w),
    h: Number(roi.h),
  });
  if (markTouched) {
    state.roiTouched = true;
  }
  if (syncInputs) {
    syncRoiInputs();
  }
  updateRoiBox();
}

function statusRoi(roi) {
  if (!roi) {
    return null;
  }
  const values = {
    x: Number(roi.roi_x),
    y: Number(roi.roi_y),
    w: Number(roi.roi_w),
    h: Number(roi.roi_h),
  };
  return Object.values(values).every(Number.isFinite) ? values : null;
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

function startRoiDrag(event) {
  if (state.stream !== "camera") {
    return;
  }
  event.preventDefault();
  event.stopPropagation();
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
    // The window-level pointer handlers below keep dragging stable if capture fails.
  }
}

function moveRoiDrag(event) {
  if (!state.drag) {
    return;
  }
  const dx = (event.clientX - state.drag.startX) / state.drag.scaleX;
  const dy = (event.clientY - state.drag.startY) / state.drag.scaleY;
  const next = resizeRoi(state.drag.roi, state.drag.handle, dx, dy);
  setRoi(next, true, true);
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
  els.startBtn.addEventListener("click", startSharpness);
  els.saveResultBtn.addEventListener("click", saveSharpnessResult);
  els.saveTestImageBtn.addEventListener("click", saveTestImage);
  els.stopBtn.addEventListener("click", stopSharpness);
  els.restartBtn.addEventListener("click", restartSharpness);
  els.refreshCameraOptionsBtn.addEventListener("click", loadCameraOptions);
  els.videoDeviceInput.addEventListener("change", loadCameraOptions);
  els.videoDeviceInput.addEventListener("blur", loadCameraOptions);
  els.autoExposureInput.addEventListener("change", updateExposureUI);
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
      setRoi(state.roi);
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
}

function init() {
  bindEvents();
  loadCameraOptions();
  syncRoiInputs();
  updateRoiBox();
  updateStream();
  pollStatus();
  state.statusTimer = window.setInterval(pollStatus, 700);
}

init();
