const state = {
  statusTimer: null,
  stream: "debug",
  streamSrc: "",
  lastStatus: null,
  cameraOptions: null,
  exposureOptions: null,
  saving: false,
  savingImage: false,
  lastSavePath: "",
  lastImageSavePath: "",
};

const FIXED_BOARD_CONFIG = {
  tag_family: "tag36h11",
  rows: 6,
  cols: 6,
  tag_size: 0.088,
  tag_spacing: 0.3,
  start_id: 0,
  tag_corner_rotation: 2,
  id_order: "row_major",
  id_origin: "bottom_left",
  origin: "center",
  detection_backend: "opencv",
  min_sample_interval_sec: 0.6,
  min_motion_px: 45,
  min_area_change_ratio: 0.10,
  try_inverted_image: true,
};

const DISTORTION_LABELS = ["k1", "k2", "p1", "p2", "k3"];
const CAMERA_MATRIX_LABELS = [
  [
    { base: "f", sub: "x" },
    { base: "s" },
    { base: "c", sub: "x" },
  ],
  [
    null,
    { base: "f", sub: "y" },
    { base: "c", sub: "y" },
  ],
  [
    null,
    null,
    null,
  ],
];

const els = {
  bridgeNote: document.querySelector("#aprilBridgeNote"),
  startBtn: document.querySelector("#aprilStartBtn"),
  saveResultBtn: document.querySelector("#aprilSaveResultBtn"),
  saveTestImageBtn: document.querySelector("#aprilSaveTestImageBtn"),
  stopBtn: document.querySelector("#aprilStopBtn"),
  stopAllBtn: document.querySelector("#aprilStopAllBtn"),
  statusPill: document.querySelector("#aprilStatusPill"),
  liveImage: document.querySelector("#aprilLiveImage"),
  imagePlaceholder: document.querySelector("#aprilImagePlaceholder"),
  tabButtons: document.querySelectorAll(".tab-button"),
  progressFill: document.querySelector("#aprilProgressFill"),
  progressText: document.querySelector("#aprilProgressText"),
  knownTags: document.querySelector("#aprilKnownTags"),
  rms: document.querySelector("#aprilRms"),
  horizontalFov: document.querySelector("#aprilHorizontalFov"),
  verticalFov: document.querySelector("#aprilVerticalFov"),
  cameraMatrix: document.querySelector("#aprilCameraMatrix"),
  distCoeffs: document.querySelector("#aprilDistCoeffs"),
  sampleCountInput: document.querySelector("#aprilSampleCountInput"),
  minTagsInput: document.querySelector("#aprilMinTagsInput"),
  imageTopicInput: document.querySelector("#aprilImageTopicInput"),
  startCameraInput: document.querySelector("#aprilStartCameraInput"),
  videoDeviceInput: document.querySelector("#aprilVideoDeviceInput"),
  cameraFormatSelect: document.querySelector("#aprilCameraFormatSelect"),
  refreshCameraOptionsBtn: document.querySelector("#aprilRefreshCameraOptionsBtn"),
  autoExposureInput: document.querySelector("#aprilAutoExposureInput"),
  exposureTimeField: document.querySelector("#aprilExposureTimeField"),
  exposureTimeInput: document.querySelector("#aprilExposureTimeInput"),
  exposureReference: document.querySelector("#aprilExposureReference"),
  showWindowInput: document.querySelector("#aprilShowWindowInput"),
  autoCaptureInput: document.querySelector("#aprilAutoCaptureInput"),
  resultProgress: document.querySelector("#aprilResultProgress"),
  resultKnownTags: document.querySelector("#aprilResultKnownTags"),
  resultRms: document.querySelector("#aprilResultRms"),
  resultHorizontalFov: document.querySelector("#aprilResultHorizontalFov"),
  resultVerticalFov: document.querySelector("#aprilResultVerticalFov"),
  resultDownloadButtons: document.querySelectorAll("[data-april-result-download]"),
  bridgeState: document.querySelector("#aprilBridgeState"),
  fpsText: document.querySelector("#aprilFpsText"),
  cameraProcessText: document.querySelector("#aprilCameraProcessText"),
  aprilProcessText: document.querySelector("#aprilProcessText"),
  nodeMessage: document.querySelector("#aprilNodeMessage"),
  logBox: document.querySelector("#aprilLogBox"),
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
  const imageSource = normalizeImageSource(els.imageTopicInput.value);
  const cameraFormat = selectedCameraFormat();
  return {
    sample_count: Math.max(3, numberValue(els.sampleCountInput, 10)),
    min_detected_tags: Math.max(1, numberValue(els.minTagsInput, 6)),
    image_topic: imageSource,
    start_camera: els.startCameraInput.checked,
    video_device: els.videoDeviceInput.value.trim() || "/dev/video0",
    pixel_format: cameraFormat.pixel_format,
    image_width: cameraFormat.image_width,
    image_height: cameraFormat.image_height,
    framerate: cameraFormat.framerate,
    auto_exposure: els.autoExposureInput.checked,
    exposure_time_absolute: Math.max(1, numberValue(els.exposureTimeInput, 166)),
    show_window: els.showWindowInput.checked,
    auto_capture: els.autoCaptureInput.checked,
    ...FIXED_BOARD_CONFIG,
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

function formatWithUnit(value, unit) {
  return value === "--" ? "--" : `${value} ${unit}`;
}

function formatUserError(message) {
  const text = String(message || "").trim();
  if (!text) {
    return "";
  }
  return text
    .replaceAll("image_topic", "图像来源")
    .replaceAll("ROS topic", "图像来源")
    .replaceAll("ROS2", "本地服务")
    .replaceAll("video_device", "摄像头设备")
    .replaceAll("start_camera", "启动摄像头")
    .replaceAll("sample_count", "采集数量")
    .replaceAll("min_detected_tags", "单张至少识别标记数")
    .replaceAll("/image_raw", "默认图像流")
    .replaceAll("topic", "图像流");
}

function formatUserMessage(message) {
  const text = String(message || "").trim();
  if (!text) {
    return "--";
  }
  if (text.includes("Waiting for images") || text.includes("No new image")) {
    return "暂未收到相机画面，请检查图像来源或摄像头连接。";
  }
  if (text.includes("No AprilTags detected")) {
    return "未识别到标定板，请调整标定板位置。";
  }
  if (text.includes("Need at least")) {
    return "识别到的标记数量不足，请让标定板更完整、更清晰。";
  }
  if (text.includes("Valid calibration frame")) {
    return "当前画面可用于标定。";
  }
  if (text.includes("Detected tags, but none match")) {
    return "识别到标记，但与当前标定板配置不匹配。";
  }
  return text
    .replaceAll("/image_raw", "图像来源")
    .replaceAll("publishers", "输入数量");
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
    els.exposureReference.textContent = `参考值：166；${error.message}`;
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
    option.dataset.sourceFormat = String(item.source_format || "");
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

async function startCalibration() {
  setBusy(true);
  try {
    state.lastSavePath = "";
    state.lastImageSavePath = "";
    const status = await requestJson("/api/aprilgrid/start", {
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

async function saveCalibrationResult() {
  setSaving(true);
  try {
    const result = await requestJson("/api/resultsnew/save", {
      method: "POST",
      body: JSON.stringify({ metric: "aprilgrid_calibration" }),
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
      body: JSON.stringify({ metric: "aprilgrid_calibration" }),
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

async function stopCalibration() {
  setBusy(true);
  try {
    const status = await requestJson("/api/aprilgrid/stop", {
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

async function stopAll() {
  setBusy(true);
  try {
    const status = await requestJson("/api/aprilgrid/stop_all", {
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

async function pollStatus() {
  try {
    const status = await requestJson("/api/aprilgrid/status");
    updateStatus(status);
    updateStream();
  } catch (error) {
    els.bridgeState.textContent = "离线";
    els.bridgeNote.textContent = "本地服务未连接。";
    els.statusPill.textContent = "发生错误";
    els.statusPill.className = "status-pill bad";
  }
}

function updateStatus(status) {
  state.lastStatus = status;
  els.bridgeState.textContent = "已连接";
  const statusText = status.status || "";
  const hasError = status.error_message && statusText === "发生错误";
  if (hasError) {
    els.bridgeNote.textContent = formatUserError(status.error_message);
  } else if (state.lastSavePath) {
    els.bridgeNote.textContent = `当前测试数据已保存：${state.lastSavePath}`;
  } else if (state.lastImageSavePath) {
    els.bridgeNote.textContent = `测试图片已保存：${state.lastImageSavePath}`;
  } else if (status.error_message) {
    els.bridgeNote.textContent = formatUserError(status.error_message);
  } else {
    els.bridgeNote.textContent = "本地服务已连接，可以开始采集标定图像。";
  }

  const target = Number(status.sample_count || currentConfig().sample_count || 10);
  const progress = Number(status.progress_count || 0);
  const ratio = Math.max(0, Math.min(1, Number(status.progress_ratio || 0)));
  els.progressText.textContent = `${progress} / ${target}`;
  els.progressFill.style.width = `${ratio * 100}%`;
  els.knownTags.textContent = String(status.known_tags || 0);

  const result = status.result || {};
  const rms = formatNumber(result.rms_reprojection_error_px, 4);
  const horizontalFov = formatNumber(result.horizontal_fov_deg, 2);
  const verticalFov = formatNumber(result.vertical_fov_deg, 2);
  const resultPath = status.result_path || "";
  els.rms.textContent = rms;
  els.horizontalFov.textContent = horizontalFov;
  els.verticalFov.textContent = verticalFov;
  updateResultDownloadButtons(Boolean(resultPath));
  els.resultProgress.textContent = `${progress} / ${target}`;
  els.resultKnownTags.textContent = String(status.known_tags || 0);
  els.resultRms.textContent = formatWithUnit(rms, "px");
  els.resultHorizontalFov.textContent = formatWithUnit(horizontalFov, "deg");
  els.resultVerticalFov.textContent = formatWithUnit(verticalFov, "deg");
  renderMatrix(result.camera_matrix);
  renderDistortion(result.distortion_coefficients);

  els.fpsText.textContent = status.camera_fps
    ? `${formatNumber(status.camera_fps, 1)} fps`
    : "-- fps";
  els.cameraProcessText.textContent = status.processes && status.processes.camera
    ? "运行中"
    : "未运行";
  els.aprilProcessText.textContent = status.processes && status.processes.aprilgrid
    ? "运行中"
    : "未运行";
  els.nodeMessage.textContent = formatUserMessage(status.message);

  updateStatusPill(status.status || "未开始");
  updateLogs(status.logs || []);
  updateButtons(status);
  updatePlaceholder(status);
}

function renderMatrix(matrix) {
  if (!Array.isArray(matrix) || matrix.length < 3) {
    els.cameraMatrix.textContent = "--";
    return;
  }

  const rows = matrix.slice(0, 3).map((row, rowIndex) => {
    const rowEl = document.createElement("div");
    rowEl.className = "matrix-row";
    const values = Array.isArray(row) ? row.slice(0, 3) : [];
    while (values.length < 3) {
      values.push(null);
    }
    values.forEach((value, colIndex) => {
      const label = CAMERA_MATRIX_LABELS[rowIndex][colIndex];
      const cell = document.createElement("div");
      cell.className = "matrix-cell";
      if (label) {
        const name = document.createElement("span");
        name.className = "matrix-param";
        name.textContent = label.base;
        if (label.sub) {
          const sub = document.createElement("sub");
          sub.textContent = label.sub;
          name.appendChild(sub);
        }
        cell.appendChild(name);
      }

      const number = document.createElement("span");
      number.className = "matrix-value";
      number.textContent = formatNumber(value, 6);

      cell.appendChild(number);
      rowEl.appendChild(cell);
    });
    return rowEl;
  });
  els.cameraMatrix.replaceChildren(...rows);
}

function renderDistortion(values) {
  if (!Array.isArray(values) || !values.length) {
    els.distCoeffs.textContent = "--";
    return;
  }

  const items = values.map((value, index) => {
    const item = document.createElement("div");
    item.className = "coeff-item";

    const name = document.createElement("span");
    name.className = "coeff-name";
    name.textContent = DISTORTION_LABELS[index] || `d${index + 1}`;

    const number = document.createElement("span");
    number.className = "coeff-value";
    number.textContent = formatNumber(value, 6);

    item.append(name, number);
    return item;
  });
  els.distCoeffs.replaceChildren(...items);
}

function updateResultDownloadButtons(hasResultFile) {
  els.resultDownloadButtons.forEach((button) => {
    button.disabled = !hasResultFile;
    button.textContent = hasResultFile ? "下载结果文件" : "暂无结果文件";
    button.title = hasResultFile ? "下载标定结果文件" : "标定完成后可下载结果文件";
  });
}

function downloadCalibrationResult() {
  window.location.href = "/api/aprilgrid/result/download";
}

function updateStatusPill(statusText) {
  els.statusPill.textContent = statusText;
  if (statusText === "正在采集") {
    els.statusPill.className = "status-pill running";
  } else if (statusText === "已完成") {
    els.statusPill.className = "status-pill done";
  } else if (statusText === "发生错误") {
    els.statusPill.className = "status-pill bad";
  } else {
    els.statusPill.className = "status-pill";
  }
}

function updateLogs(logs) {
  const tail = logs.slice(-32);
  els.logBox.textContent = tail.join("\n");
  els.logBox.scrollTop = els.logBox.scrollHeight;
}

function updateButtons(status) {
  const running = Boolean(status.running);
  els.startBtn.disabled = running;
  els.stopBtn.disabled = !running && !(status.processes && status.processes.aprilgrid);
  els.saveResultBtn.disabled = state.saving;
  els.saveTestImageBtn.disabled = state.savingImage;
}

function updatePlaceholder(status) {
  const imageInfo = state.stream === "debug" ? status.debug_image : status.camera;
  const hasImage = imageInfo && imageInfo.received_sec;
  els.imagePlaceholder.classList.toggle("hidden", Boolean(hasImage));
}

function updateStream() {
  const nextSrc = state.stream === "debug"
    ? "/stream/aprilgrid_debug.mjpg"
    : "/stream/camera.mjpg";

  if (state.streamSrc !== nextSrc) {
    state.streamSrc = nextSrc;
    els.liveImage.src = nextSrc;
  }
}

function setStream(stream) {
  state.stream = stream;
  els.tabButtons.forEach((button) => {
    button.classList.toggle("active", button.dataset.stream === stream);
  });
  updateStream();
  if (state.lastStatus) {
    updatePlaceholder(state.lastStatus);
  }
}

function setBusy(isBusy) {
  els.startBtn.classList.toggle("busy", isBusy);
  els.stopBtn.classList.toggle("busy", isBusy);
  els.stopAllBtn.classList.toggle("busy", isBusy);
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

function bindEvents() {
  els.startBtn.addEventListener("click", startCalibration);
  els.saveResultBtn.addEventListener("click", saveCalibrationResult);
  els.saveTestImageBtn.addEventListener("click", saveTestImage);
  els.stopBtn.addEventListener("click", stopCalibration);
  els.stopAllBtn.addEventListener("click", stopAll);
  els.refreshCameraOptionsBtn.addEventListener("click", loadCameraOptions);
  els.videoDeviceInput.addEventListener("change", loadCameraOptions);
  els.videoDeviceInput.addEventListener("blur", loadCameraOptions);
  els.autoExposureInput.addEventListener("change", updateExposureUI);
  els.resultDownloadButtons.forEach((button) => {
    button.addEventListener("click", downloadCalibrationResult);
  });
  els.tabButtons.forEach((button) => {
    button.addEventListener("click", () => setStream(button.dataset.stream));
  });
  els.liveImage.addEventListener("error", () => {
    els.imagePlaceholder.classList.remove("hidden");
  });
}

function init() {
  bindEvents();
  loadCameraOptions();
  renderMatrix(null);
  updateStream();
  pollStatus();
  state.statusTimer = window.setInterval(pollStatus, 700);
}

init();
