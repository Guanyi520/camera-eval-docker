const state = {
  statusTimer: null,
  stream: "overlay",
  lastStatus: null,
  streamSrc: "",
  cameraOptions: null,
  exposureOptions: null,
  busy: false,
  saving: false,
  savingImage: false,
  lastSavePath: "",
  lastImageSavePath: "",
};

const els = {
  bridgeNote: document.querySelector("#bridgeNote"),
  startBtn: document.querySelector("#startBtn"),
  saveResultBtn: document.querySelector("#saveResultBtn"),
  saveTestImageBtn: document.querySelector("#saveTestImageBtn"),
  stopBtn: document.querySelector("#stopBtn"),
  stopAllBtn: document.querySelector("#stopAllBtn"),
  statusPill: document.querySelector("#statusPill"),
  liveImage: document.querySelector("#liveImage"),
  imagePlaceholder: document.querySelector("#imagePlaceholder"),
  tabButtons: document.querySelectorAll(".tab-button"),
  progressFill: document.querySelector("#progressFill"),
  progressText: document.querySelector("#progressText"),
  latestDelay: document.querySelector("#latestDelay"),
  currentMean: document.querySelector("#currentMean"),
  finalMean: document.querySelector("#finalMean"),
  finalMeanHint: document.querySelector("#finalMeanHint"),
  sampleRows: document.querySelector("#sampleRows"),
  csvPath: document.querySelector("#csvPath"),
  sampleCountInput: document.querySelector("#sampleCountInput"),
  filterOutliersInput: document.querySelector("#filterOutliersInput"),
  maxValidDelayInput: document.querySelector("#maxValidDelayInput"),
  imageTopicInput: document.querySelector("#imageTopicInput"),
  startCameraInput: document.querySelector("#startCameraInput"),
  videoDeviceInput: document.querySelector("#videoDeviceInput"),
  cameraFormatSelect: document.querySelector("#cameraFormatSelect"),
  refreshCameraOptionsBtn: document.querySelector("#refreshCameraOptionsBtn"),
  autoExposureInput: document.querySelector("#autoExposureInput"),
  exposureTimeField: document.querySelector("#exposureTimeField"),
  exposureTimeInput: document.querySelector("#exposureTimeInput"),
  exposureReference: document.querySelector("#exposureReference"),
  showWindowInput: document.querySelector("#showWindowInput"),
  bridgeState: document.querySelector("#bridgeState"),
  fpsText: document.querySelector("#fpsText"),
  cameraProcessText: document.querySelector("#cameraProcessText"),
  evalProcessText: document.querySelector("#evalProcessText"),
  logBox: document.querySelector("#logBox"),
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
    sample_count: Math.max(1, numberValue(els.sampleCountInput, 5)),
    filter_outliers: els.filterOutliersInput.checked,
    max_valid_delay_ms: Math.max(1, Number(els.maxValidDelayInput.value) || 1000),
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
    roi_x: 0,
    roi_y: 0,
    roi_w: 320,
    roi_h: 120,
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

function formatNumber(value, digits = 1) {
  if (value === null || value === undefined || Number.isNaN(Number(value))) {
    return "--";
  }
  return Number(value).toFixed(digits);
}

function formatTime(sec) {
  if (!sec) {
    return "--";
  }
  const date = new Date(sec * 1000);
  return date.toLocaleTimeString();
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
    .replaceAll("image_topic", "图像来源")
    .replaceAll("ROS topic", "图像来源")
    .replaceAll("ROS2", "本地服务")
    .replaceAll("video_device", "摄像头设备")
    .replaceAll("start_camera", "启动摄像头")
    .replaceAll("sample_count", "采集数量")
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

async function startTest() {
  setBusy(true);
  try {
    state.lastSavePath = "";
    state.lastImageSavePath = "";
    const status = await requestJson("/api/start", {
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

async function stopTest() {
  setBusy(true);
  try {
    const status = await requestJson("/api/stop", { method: "POST", body: "{}" });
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
    const status = await requestJson("/api/stop_all", { method: "POST", body: "{}" });
    updateStatus(status);
  } catch (error) {
    setError(error.message);
  } finally {
    setBusy(false);
  }
}

async function saveResult() {
  setSaving(true);
  try {
    const result = await requestJson("/api/resultsnew/save", {
      method: "POST",
      body: JSON.stringify({ metric: "response_time" }),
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
      body: JSON.stringify({ metric: "response_time" }),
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

async function pollStatus() {
  try {
    const status = await requestJson("/api/status");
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
    els.bridgeNote.textContent = "本地服务已连接，可以开始采集响应时间数据。";
  }

  const target = Number(status.sample_count || currentConfig().sample_count || 5);
  const progress = Number(status.progress_count || 0);
  const ratio = Math.max(0, Math.min(1, Number(status.progress_ratio || 0)));
  els.progressText.textContent = `${progress} / ${target}`;
  els.progressFill.style.width = `${ratio * 100}%`;

  els.latestDelay.textContent = formatNumber(status.latest_delay_ms);
  els.currentMean.textContent = formatNumber(status.current_mean_response_time_ms);
  els.finalMean.textContent = formatNumber(status.mean_response_time_ms);
  updateFilterHint(status);
  els.csvPath.textContent = status.csv_path ? `CSV: ${status.csv_path}` : "CSV: --";
  els.fpsText.textContent = status.camera_fps
    ? `${formatNumber(status.camera_fps, 1)} fps`
    : "-- fps";
  els.cameraProcessText.textContent = status.processes && status.processes.camera
    ? "运行中"
    : "未运行";
  els.evalProcessText.textContent = status.processes && status.processes.eval
    ? "运行中"
    : "未运行";

  updateStatusPill(status.status || "未开始");
  updateSamples(status.samples || []);
  updateLogs(status.logs || []);
  updateButtons(status);
  updatePlaceholder(status);
}

function updateFilterHint(status) {
  const filter = status.outlier_filter || {};
  if (!filter.enabled) {
    els.finalMeanHint.textContent = "未剔除异常值";
    return;
  }

  const excluded = Number(filter.excluded_count || 0);
  const included = Number(filter.included_count || 0);
  const limit = formatNumber(filter.max_valid_delay_ms, 0);
  const rawMean = formatNumber(status.raw_mean_response_time_ms);
  els.finalMeanHint.textContent = excluded > 0
    ? `保留 ${included} 帧，剔除 ${excluded} 帧；阈值 ${limit} ms；原始均值 ${rawMean} ms`
    : `保留 ${included} 帧；阈值 ${limit} ms`;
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

function updateSamples(samples) {
  if (!samples.length) {
    els.sampleRows.innerHTML = '<tr><td colspan="9">暂无样本</td></tr>';
    return;
  }

  els.sampleRows.innerHTML = samples
    .map((sample) => {
      const included = sample.included_in_mean !== false;
      const statText = included
        ? "参与"
        : `剔除 ${sample.exclude_reason || ""}`.trim();
      const frameId = sample.frame_id ?? "--";
      return `
      <tr class="${included ? "" : "excluded-sample"}">
        <td>${sample.sample_index ?? "--"}</td>
        <td>${formatNumber(sample.delay_ms, 3)}</td>
        <td>${formatTime(sample.wall_time_sec || sample.received_time_sec)}</td>
        <td>${formatNumber(sample.real_time_ms, 3)}</td>
        <td>${formatNumber(sample.camera_time_ms, 3)}</td>
        <td>${escapeHtml(frameId)}</td>
        <td>${formatNumber(sample.confidence, 3)}</td>
        <td><span class="${included ? "sample-included" : "sample-excluded"}">${escapeHtml(statText)}</span></td>
        <td>${escapeHtml(formatSampleSource(sample.source))}</td>
      </tr>
    `;
    })
    .join("");
}

function formatSampleSource(source) {
  if (!source) {
    return "图像流";
  }
  if (source === "topic") {
    return "图像流";
  }
  if (source === "camera") {
    return "摄像头";
  }
  if (source === "log") {
    return "实时采集";
  }
  if (source === "csv") {
    return "结果文件";
  }
  return source;
}

function updateLogs(logs) {
  const tail = logs.slice(-32);
  els.logBox.textContent = tail.join("\n");
  els.logBox.scrollTop = els.logBox.scrollHeight;
}

function updateButtons(status) {
  const running = Boolean(status.running);
  els.startBtn.disabled = state.busy || running;
  els.stopBtn.disabled = state.busy || (
    !running && !(status.processes && status.processes.eval)
  );
  els.stopAllBtn.disabled = state.busy;
  els.saveResultBtn.disabled = state.saving;
  els.saveTestImageBtn.disabled = state.savingImage;
}

function updatePlaceholder(status) {
  const imageInfo = state.stream === "overlay" ? status.overlay : status.camera;
  const hasImage = imageInfo && imageInfo.received_sec;
  els.imagePlaceholder.classList.toggle("hidden", Boolean(hasImage));
}

function updateStream() {
  const nextSrc = state.stream === "overlay"
    ? "/stream/overlay.mjpg"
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
  state.busy = isBusy;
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
  els.startBtn.addEventListener("click", startTest);
  els.saveResultBtn.addEventListener("click", saveResult);
  els.saveTestImageBtn.addEventListener("click", saveTestImage);
  els.stopBtn.addEventListener("click", stopTest);
  els.stopAllBtn.addEventListener("click", stopAll);
  els.refreshCameraOptionsBtn.addEventListener("click", loadCameraOptions);
  els.videoDeviceInput.addEventListener("change", loadCameraOptions);
  els.videoDeviceInput.addEventListener("blur", loadCameraOptions);
  els.autoExposureInput.addEventListener("change", updateExposureUI);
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
  updateStream();
  pollStatus();
  state.statusTimer = window.setInterval(pollStatus, 600);
}

init();
