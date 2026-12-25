// 库位状态地图 + ROS 2 同层多车与双色轨迹叠加层（只读展示，不向车辆下发运动命令）
window.ShuttleHeatmap = (function () {
    'use strict';

    var SVG_NS = 'http://www.w3.org/2000/svg';
    var MAP_POLL_MS = 1000;
    var FLEET_POLL_MS = 400;

    var TASK_SOURCE_PES = 1;
    var TASK_SOURCE_SELF = 2;
    var COLOR_PES = '#2563eb';   // PES 上位机下发轨迹：蓝色
    var COLOR_SELF = '#f97316';  // 车端自主轨迹：橙色

    var layerSelect = document.getElementById('heatmapLayer');
    var refreshBtn = document.getElementById('heatmapRefresh');
    var followCheckbox = document.getElementById('fleetFollowLayer');
    var grid = document.getElementById('heatmapGrid');
    var overlay = document.getElementById('fleetOverlay');
    var statusEl = document.getElementById('heatmapStatus');
    var metaEl = document.getElementById('heatmapMeta');
    var positionEl = document.getElementById('heatmapPosition');
    var fleetMetaEl = document.getElementById('fleetMeta');
    var fleetCardsEl = document.getElementById('fleetCards');

    var active = false;
    var followSelfLayer = followCheckbox ? !!followCheckbox.checked : true;
    var mapTimer = null;
    var fleetTimer = null;
    var mapRequest = null;
    var fleetRequest = null;
    var mapRequestId = 0;
    var fleetRequestId = 0;

    var selectedLayer = null;
    var knownLayers = [];
    var lastMapData = null;
    var lastRenderKey = null;
    var lastLayerStats = null;
    var fleetData = null;
    var tcpVehicle = null;          // 来自 TCP 5000 show_data[100..102] 的本车兜底点位
    var cells = Object.create(null); // key: "x/y/z" -> DOM element
    var xyCells = Object.create(null); // key: "x/y" -> DOM element

    function escapeHtml(text) {
        return String(text == null ? '' : text)
            .replace(/&/g, '&amp;')
            .replace(/</g, '&lt;')
            .replace(/>/g, '&gt;')
            .replace(/"/g, '&quot;');
    }

    function formatShortTime(unixSeconds) {
        if (!unixSeconds) return '';
        var d = new Date(unixSeconds * 1000);
        if (isNaN(d.getTime())) return '';
        var hh = String(d.getHours()).padStart(2, '0');
        var mm = String(d.getMinutes()).padStart(2, '0');
        var ss = String(d.getSeconds()).padStart(2, '0');
        return hh + ':' + mm + ':' + ss;
    }

    function setStatus(message, error) {
        if (!statusEl) return;
        statusEl.textContent = message || '';
        statusEl.className = error ? 'heatmap-status heatmap-error' : 'heatmap-status';
    }

    function getStateBadgeClass(carState) {
        switch (carState) {
            case 1: return 'badge-state-ready';
            case 2: return 'badge-state-busy';
            case 3: return 'badge-state-charging';
            case 4: return 'badge-state-control';
            case 5: return 'badge-state-error';
            default: return '';
        }
    }

    // 确定当前页面展示楼层：优先用户选层，其次 CSV 当前层、ROS 2 活跃层或本车 TCP 坐标层
    function getDisplayLayer() {
        if (selectedLayer !== null && selectedLayer !== undefined && !isNaN(selectedLayer)) {
            return selectedLayer;
        }
        if (lastMapData && lastMapData.layer !== null && lastMapData.layer !== undefined) {
            return lastMapData.layer;
        }
        if (fleetData && fleetData.active_layer > 0) {
            return fleetData.active_layer;
        }
        if (tcpVehicle && tcpVehicle.z > 0) {
            return tcpVehicle.z;
        }
        return null;
    }

    function getFallbackSelf() {
        if (!tcpVehicle) return null;
        if (!tcpVehicle.x && !tcpVehicle.y && !tcpVehicle.z) return null;
        return {
            board_id: 0,
            is_self: true,
            cur_x: tcpVehicle.x,
            cur_y: tcpVehicle.y,
            cur_z: tcpVehicle.z,
            has_trajectory: false,
            task_source: 0,
            task_source_label: 'NONE',
            car_state: tcpVehicle.car_state || 0,
            car_state_label: tcpVehicle.car_state_label || '',
            battery_pct: tcpVehicle.battery_pct || 0,
            is_charging: !!tcpVehicle.is_charging,
            has_error: !!tcpVehicle.has_error,
            has_rack: false
        };
    }

    // 过滤出属于当前楼层的车辆列表；ROS 2 离线时回退为本车 TCP 5000 点位
    function getVehiclesForLayer(layer) {
        var list = [];
        if (layer === null || layer === undefined) return list;
        if (fleetData && fleetData.status === 'success' && Array.isArray(fleetData.vehicles)) {
            for (var i = 0; i < fleetData.vehicles.length; i++) {
                var v = fleetData.vehicles[i];
                if (!v) continue;
                if (v.cur_z === layer || (v.has_trajectory && (v.start_z === layer || v.end_z === layer))) {
                    list.push(v);
                }
            }
            return list;
        }
        var fb = getFallbackSelf();
        if (fb && fb.cur_z === layer) {
            list.push(fb);
        }
        return list;
    }

    function updateLayerSelect(layers, currentLayer) {
        if (!layerSelect) return;
        var merged = Object.create(null);
        if (Array.isArray(layers)) {
            knownLayers = layers.slice();
            for (var i = 0; i < layers.length; i++) {
                merged[layers[i]] = true;
            }
        } else {
            for (var k = 0; k < knownLayers.length; k++) {
                merged[knownLayers[k]] = true;
            }
        }
        if (fleetData && fleetData.active_layer > 0) {
            merged[fleetData.active_layer] = true;
        }
        if (currentLayer !== null && currentLayer !== undefined && currentLayer > 0) {
            merged[currentLayer] = true;
        }

        var sorted = Object.keys(merged).map(function (v) { return Number(v); })
            .filter(function (n) { return !isNaN(n) && n > 0; })
            .sort(function (a, b) { return a - b; });

        var keys = sorted.join(',');
        if (layerSelect.getAttribute('data-layers') !== keys) {
            layerSelect.innerHTML = '';
            sorted.forEach(function (layer) {
                var option = document.createElement('option');
                option.value = String(layer);
                option.textContent = '第 ' + layer + ' 层';
                layerSelect.appendChild(option);
            });
            layerSelect.setAttribute('data-layers', keys);
        }

        layerSelect.disabled = sorted.length === 0;
        if (currentLayer !== null && currentLayer !== undefined && merged[currentLayer]) {
            layerSelect.value = String(currentLayer);
        } else if (sorted.length > 0 && selectedLayer === null) {
            selectedLayer = sorted[0];
            layerSelect.value = String(selectedLayer);
        }
    }

    // 现场尚未生成 position_data.csv 时，根据当前层车辆与轨迹坐标生成兜底临时网格
    function buildSyntheticPoints(layer, vehicles) {
        if (layer === null || layer === undefined || !vehicles.length) return [];
        var xs = [];
        var ys = [];
        for (var i = 0; i < vehicles.length; i++) {
            var v = vehicles[i];
            if (v.cur_x > 0 && v.cur_y > 0) {
                xs.push(v.cur_x);
                ys.push(v.cur_y);
            }
            if (v.has_trajectory) {
                if (Array.isArray(v.path) && v.path.length >= 2) {
                    for (var pi = 0; pi < v.path.length; pi++) {
                        var wp = v.path[pi];
                        if (Array.isArray(wp) && wp.length >= 2 && wp[0] > 0 && wp[1] > 0) {
                            xs.push(wp[0]);
                            ys.push(wp[1]);
                        }
                    }
                }
                if (v.start_x > 0 && v.start_y > 0) {
                    xs.push(v.start_x);
                    ys.push(v.start_y);
                }
                if (v.end_x > 0 && v.end_y > 0) {
                    xs.push(v.end_x);
                    ys.push(v.end_y);
                }
            }
        }
        if (!xs.length || !ys.length) return [];
        var minX = Math.min.apply(null, xs);
        var maxX = Math.max.apply(null, xs);
        var minY = Math.min.apply(null, ys);
        var maxY = Math.max.apply(null, ys);
        if (maxX - minX > 40) maxX = minX + 40;
        if (maxY - minY > 40) maxY = minY + 40;

        var pts = [];
        for (var x = minX; x <= maxX; x++) {
            for (var y = minY; y <= maxY; y++) {
                pts.push({
                    code: x + '/' + y + '/' + layer,
                    x: x,
                    y: y,
                    z: layer,
                    distance_x: null,
                    distance_y: null,
                    state: 0,
                    junction: 0,
                    location: 1,
                    pallet_id: '',
                    synthetic: true
                });
            }
        }
        return pts;
    }

    function createSvgEl(tag, attrs) {
        var node = document.createElementNS(SVG_NS, tag);
        if (attrs) {
            var keys = Object.keys(attrs);
            for (var i = 0; i < keys.length; i++) {
                node.setAttribute(keys[i], String(attrs[keys[i]]));
            }
        }
        return node;
    }

    function clearOverlay() {
        if (overlay) overlay.innerHTML = '';
    }

    function getCellCenter(x, y) {
        var cell = xyCells[x + '/' + y];
        if (!cell) return null;
        return {
            x: cell.offsetLeft + cell.offsetWidth / 2,
            y: cell.offsetTop + cell.offsetHeight / 2
        };
    }

    // 解析单台车的完整折线关键点（优先使用后端透传的 path，缺失时兼容旧版 start -> end 两点）
    function resolveTrajectoryWaypoints(item, layer) {
        if (!item || !item.has_trajectory) return [];
        var raw = [];
        if (Array.isArray(item.path) && item.path.length >= 2) {
            for (var i = 0; i < item.path.length; i++) {
                var p = item.path[i];
                if (!Array.isArray(p) || p.length < 3) continue;
                var px = Number(p[0]);
                var py = Number(p[1]);
                var pz = Number(p[2]);
                if (!(px > 0 && py > 0 && pz > 0)) continue;
                if (layer !== null && layer !== undefined && pz !== layer) continue;
                if (raw.length > 0 && raw[raw.length - 1][0] === px && raw[raw.length - 1][1] === py) {
                    continue;
                }
                raw.push([px, py, pz]);
            }
        }
        if (raw.length >= 2) {
            return raw;
        }

        // 兼容旧版 2 点轨迹（同轴直连；异轴且无 path 时保留 L 形兜底）
        if (item.start_z !== layer && item.end_z !== layer) return [];
        if (item.start_x === item.end_x && item.start_y === item.end_y) return [];
        if (!(item.start_x > 0 && item.start_y > 0 && item.end_x > 0 && item.end_y > 0)) return [];
        return [
            [item.start_x, item.start_y, item.start_z],
            [item.end_x, item.end_y, item.end_z]
        ];
    }

    // 格式化车辆卡片中的轨迹文本：3~4 点展示完整拐点序列，超长则显示总起终点与段数
    function formatTrajectoryText(item, layer) {
        var wps = resolveTrajectoryWaypoints(item, layer);
        if (wps.length >= 2 && wps.length <= 4) {
            var parts = [];
            for (var i = 0; i < wps.length; i++) {
                parts.push(wps[i][0] + '/' + wps[i][1] + '/' + wps[i][2]);
            }
            return parts.join(' &rarr; ');
        }
        if (wps.length > 4) {
            var first = wps[0];
            var last = wps[wps.length - 1];
            return first[0] + '/' + first[1] + '/' + first[2] +
                ' &rarr; ' + last[0] + '/' + last[1] + '/' + last[2] +
                ' (' + (wps.length - 1) + '段)';
        }
        return item.start_x + '/' + item.start_y + '/' + item.start_z +
            ' &rarr; ' + item.end_x + '/' + item.end_y + '/' + item.end_z;
    }

    // 统计当前楼层库位分布（可放货位总数、有货数、空闲数、转弯道数）
    function computeLayerStats(points, layer, usingSynthetic, updatedAt) {
        var storageTotal = 0;
        var occupied = 0;
        var free = 0;
        var reserved = 0;
        for (var i = 0; i < points.length; i++) {
            var p = points[i];
            var isAisle = (p.junction === 1);
            var isNonLoc = (p.location === 0);
            if (!isAisle && !isNonLoc) {
                storageTotal++;
                if (p.state === 0) free++;
            }
            if (p.state === 2) occupied++;
            else if (p.state === 1) reserved++;
        }
        return {
            layer: layer,
            totalPoints: points.length,
            storageTotal: storageTotal,
            occupied: occupied,
            free: free,
            reserved: reserved,
            usingSynthetic: !!usingSynthetic,
            updatedAt: updatedAt || 0
        };
    }

    // 刷新顶部 KPI 胶囊条（融合楼层库位统计与实时在线车数）
    function renderSummaryChips(vehicleCount) {
        if (!metaEl) return;
        if (!lastLayerStats) {
            metaEl.innerHTML = '<span class="map-kpi-chip">等待加载地图...</span>';
            return;
        }
        var s = lastLayerStats;
        var chips = [];
        if (s.usingSynthetic) {
            chips.push('<span class="map-kpi-chip">第 <strong>' + escapeHtml(s.layer) + '</strong> 层（临时网格）</span>');
        } else {
            chips.push('<span class="map-kpi-chip">第 <strong>' + escapeHtml(s.layer) + '</strong> 层 · 共 <strong>' + s.totalPoints + '</strong> 点</span>');
            chips.push('<span class="map-kpi-chip">货位 <strong>' + s.storageTotal + '</strong></span>');
            chips.push('<span class="map-kpi-chip kpi-occupied">有货 <strong>' + s.occupied + '</strong></span>');
            chips.push('<span class="map-kpi-chip kpi-free">空闲 <strong>' + s.free + '</strong></span>');
            if (s.reserved > 0) {
                chips.push('<span class="map-kpi-chip">预约 <strong>' + s.reserved + '</strong></span>');
            }
        }
        chips.push('<span class="map-kpi-chip kpi-fleet">同层车辆 <strong>' + vehicleCount + '</strong></span>');
        var timeStr = formatShortTime(s.updatedAt);
        if (timeStr) {
            chips.push('<span class="map-kpi-chip kpi-time">更新 ' + escapeHtml(timeStr) + '</span>');
        }
        metaEl.innerHTML = chips.join('');
    }

    // 渲染本车点位胶囊、ROS 2 同步状态胶囊与同层在线车辆卡片
    function renderFleetPanel() {
        var layer = getDisplayLayer();
        var vehicles = getVehiclesForLayer(layer);
        renderSummaryChips(vehicles.length);

        // 1. 本车点位胶囊
        if (positionEl) {
            var selfCar = (fleetData && fleetData.self_online && fleetData.self)
                ? fleetData.self
                : getFallbackSelf();
            if (!selfCar) {
                positionEl.textContent = '本车点位：待上报';
            } else {
                var code = selfCar.cur_x + '/' + selfCar.cur_y + '/' + selfCar.cur_z;
                var text = '本车点位：' + code;
                if (layer !== null && selfCar.cur_z !== layer) {
                    text += '（位于第' + selfCar.cur_z + '层）';
                } else if (Object.keys(cells).length > 0 && !cells[code]) {
                    text += '（未在地图内）';
                }
                if (fleetData && fleetData.self_online && fleetData.self && selfCar.car_state_label) {
                    text += ' · ' + selfCar.car_state_label;
                }
                positionEl.textContent = text;
            }
        }

        if (!fleetMetaEl || !fleetCardsEl) return;

        // 2. ROS 2 同步状态胶囊
        if (!fleetData || fleetData.status !== 'success') {
            fleetMetaEl.classList.add('is-offline');
            fleetMetaEl.innerHTML = '<span class="sync-dot"></span><span>ROS 2 节点离线（保留显示本地地图）</span>';
            fleetCardsEl.innerHTML = '';
            return;
        }

        fleetMetaEl.classList.remove('is-offline');
        var topicText = fleetData.topic || '等待确定楼层';
        var peerCount = fleetData.peer_count || 0;
        fleetMetaEl.innerHTML =
            '<span class="sync-dot"></span>' +
            '<span>ROS 2 在线 · ' + escapeHtml(topicText) +
            ' · 他车 ' + peerCount + ' 台</span>';

        // 无在线车辆时收起卡片区，保持界面紧凑
        if (!vehicles.length) {
            fleetCardsEl.innerHTML = '';
            return;
        }

        var html = [];
        for (var i = 0; i < vehicles.length; i++) {
            var v = vehicles[i];
            var cardCls = 'fleet-card' +
                (v.is_self ? ' is-self' : '') +
                ((v.has_error || v.car_state === 5) ? ' has-error' : '');
            var roleBadge = v.is_self
                ? '<span class="fleet-badge badge-self-car">本车 #' + escapeHtml(v.board_id) + '</span>'
                : '<span class="fleet-badge badge-peer-car">他车 #' + escapeHtml(v.board_id) + '</span>';
            var stateBadge = '<span class="fleet-badge ' + getStateBadgeClass(v.car_state) + '">' +
                escapeHtml(v.car_state_label || '未知') + '</span>';

            // 测试车未接 485 电池时 battery_pct 为 0，不误报低电红色
            var batHtml;
            if (v.battery_pct > 0 || v.is_charging) {
                var lowCls = (v.battery_pct > 0 && v.battery_pct <= 25 && !v.is_charging) ? ' is-low' : '';
                batHtml = '<span class="fleet-battery-pill' + lowCls + '">' +
                    v.battery_pct + '%' + (v.is_charging ? ' ⚡' : '') + '</span>';
            } else {
                batHtml = '<span class="fleet-battery-pill is-muted">电量 --</span>';
            }

            var rackChip = v.has_rack
                ? '<span class="fleet-rack-chip has-rack">载货</span>'
                : '<span class="fleet-rack-chip">空载</span>';

            var trajHtml = '<span style="color:#94a3b8;">轨迹：待命</span>';
            if (v.has_trajectory) {
                var isSelfSrc = (v.task_source === TASK_SOURCE_SELF);
                var srcBadge = isSelfSrc
                    ? '<span class="fleet-badge badge-self-traj">自主</span>'
                    : '<span class="fleet-badge badge-pes">PES</span>';
                trajHtml = '轨迹：<strong>' + formatTrajectoryText(v, layer) + '</strong> ' + srcBadge;
            }

            html.push(
                '<div class="' + cardCls + '">' +
                    '<div class="fleet-card-head">' +
                        '<span class="fleet-card-badges">' + roleBadge + stateBadge + '</span>' +
                        batHtml +
                    '</div>' +
                    '<div class="fleet-card-row">位置：<strong>' + v.cur_x + '/' + v.cur_y + '/' + v.cur_z + '</strong>' + rackChip + '</div>' +
                    '<div class="fleet-card-row">' + trajHtml + '</div>' +
                '</div>'
            );
        }
        fleetCardsEl.innerHTML = html.join('');
    }

    // 增量叠加本车/同层他车网格角标与 SVG 双色轨迹（不重建底图网格）
    function renderFleetOverlay() {
        if (!grid) return;
        var layer = getDisplayLayer();
        var vehicles = getVehiclesForLayer(layer);
        var hasRosFleet = !!(fleetData && fleetData.status === 'success' && Array.isArray(fleetData.vehicles));

        // 1. 清除旧的车辆高亮与角标
        var keys = Object.keys(xyCells);
        for (var i = 0; i < keys.length; i++) {
            var c = xyCells[keys[i]];
            c.classList.remove('is-vehicle', 'is-peer-vehicle', 'is-vehicle-error', 'is-fleet-managed');
            var oldStack = c.querySelector('.cell-vehicle-stack');
            if (oldStack) c.removeChild(oldStack);
        }

        // 2. 在对应格子上渲染车辆标记
        if (!hasRosFleet) {
            var fb = getFallbackSelf();
            if (fb && layer !== null && fb.cur_z === layer) {
                var fbCode = fb.cur_x + '/' + fb.cur_y + '/' + fb.cur_z;
                if (cells[fbCode]) {
                    cells[fbCode].classList.add('is-vehicle');
                }
            }
            clearOverlay();
            renderFleetPanel();
            return;
        }

        var cellVehicles = Object.create(null);
        for (var vi = 0; vi < vehicles.length; vi++) {
            var v = vehicles[vi];
            if (v.cur_z !== layer || (!v.cur_x && !v.cur_y)) continue;
            var xyKey = v.cur_x + '/' + v.cur_y;
            if (!cellVehicles[xyKey]) cellVehicles[xyKey] = [];
            cellVehicles[xyKey].push(v);
        }

        var occKeys = Object.keys(cellVehicles);
        for (var oi = 0; oi < occKeys.length; oi++) {
            var k = occKeys[oi];
            var cell = xyCells[k];
            if (!cell) continue;
            var group = cellVehicles[k];
            cell.classList.add('is-fleet-managed');

            var hasSelf = false, hasPeer = false, hasErr = false;
            var stack = document.createElement('div');
            stack.className = 'cell-vehicle-stack';

            for (var gi = 0; gi < group.length; gi++) {
                var car = group[gi];
                if (car.is_self) hasSelf = true;
                else hasPeer = true;
                if (car.has_error || car.car_state === 5) hasErr = true;

                var tag = document.createElement('span');
                tag.className = 'cell-vehicle-tag ' +
                    ((car.has_error || car.car_state === 5)
                        ? 'tag-error'
                        : (car.is_self ? 'tag-self' : 'tag-peer'));

                var idText = car.board_id ? ('#' + car.board_id) : '';
                var prefix = car.is_self ? ('本车' + idText) : ('车' + idText);
                // 有真实电量或充电时附带电量，避免无 485 电池测试车满屏显示 "0%"
                if (car.battery_pct > 0 || car.is_charging) {
                    tag.textContent = prefix + ' ' + (car.is_charging ? '⚡' : '') + car.battery_pct + '%';
                } else {
                    tag.textContent = prefix;
                }
                stack.appendChild(tag);
            }

            if (hasSelf) cell.classList.add('is-vehicle');
            else if (hasPeer) cell.classList.add('is-peer-vehicle');
            if (hasErr) cell.classList.add('is-vehicle-error');
            cell.appendChild(stack);
        }

        // 3. 在顶层 SVG 上绘制双色轨迹（PES=蓝实线，车端自主=橙虚线）
        if (overlay) {
            var width = grid.scrollWidth || grid.offsetWidth;
            var height = grid.scrollHeight || grid.offsetHeight;
            overlay.setAttribute('width', String(width));
            overlay.setAttribute('height', String(height));
            overlay.setAttribute('viewBox', '0 0 ' + width + ' ' + height);
            overlay.innerHTML = '';

            var defs = createSvgEl('defs');
            function addArrowMarker(id, color) {
                var marker = createSvgEl('marker', {
                    id: id,
                    viewBox: '0 0 10 10',
                    refX: '8',
                    refY: '5',
                    markerWidth: '6',
                    markerHeight: '6',
                    orient: 'auto-start-reverse'
                });
                marker.appendChild(createSvgEl('path', {
                    d: 'M 0 1 L 10 5 L 0 9 z',
                    fill: color
                }));
                defs.appendChild(marker);
            }
            addArrowMarker('arrow-pes', COLOR_PES);
            addArrowMarker('arrow-self', COLOR_SELF);
            overlay.appendChild(defs);

            var laneCounters = Object.create(null);
            for (var ti = 0; ti < vehicles.length; ti++) {
                var item = vehicles[ti];
                var logicalPts = resolveTrajectoryWaypoints(item, layer);
                if (logicalPts.length < 2) continue;

                var screenPts = [];
                for (var pi = 0; pi < logicalPts.length; pi++) {
                    var center = getCellCenter(logicalPts[pi][0], logicalPts[pi][1]);
                    if (center) {
                        if (screenPts.length > 0 &&
                            screenPts[screenPts.length - 1].x === center.x &&
                            screenPts[screenPts.length - 1].y === center.y) {
                            continue;
                        }
                        screenPts.push({ x: center.x, y: center.y });
                    }
                }
                if (screenPts.length < 2) continue;

                // 兼容仅传 2 个异轴点的旧数据：自动补直角 L 形拐点
                if (screenPts.length === 2 &&
                    logicalPts[0][0] !== logicalPts[1][0] &&
                    logicalPts[0][1] !== logicalPts[1][1]) {
                    screenPts = [
                        screenPts[0],
                        { x: screenPts[1].x, y: screenPts[0].y },
                        screenPts[1]
                    ];
                }

                // 多车共享同条直线或相近折线时微调偏移，避免箭头完全重合
                var firstPt = logicalPts[0];
                var lastPt = logicalPts[logicalPts.length - 1];
                var laneKey;
                if (screenPts.length === 2 && firstPt[0] === lastPt[0]) {
                    laneKey = 'R:' + firstPt[0];
                } else if (screenPts.length === 2 && firstPt[1] === lastPt[1]) {
                    laneKey = 'C:' + firstPt[1];
                } else {
                    laneKey = 'P:' + firstPt[0] + '/' + firstPt[1] + '->' + lastPt[0] + '/' + lastPt[1];
                }
                var laneIdx = laneCounters[laneKey] || 0;
                laneCounters[laneKey] = laneIdx + 1;
                var shift = (laneIdx === 0) ? 0 : ((laneIdx % 2 === 1 ? 1 : -1) * Math.ceil(laneIdx / 2) * 8);

                var drawPts = [];
                if (screenPts.length === 2 && shift !== 0) {
                    var dx = screenPts[1].x - screenPts[0].x;
                    var dy = screenPts[1].y - screenPts[0].y;
                    var len = Math.sqrt(dx * dx + dy * dy) || 1;
                    var nx = -dy / len;
                    var ny = dx / len;
                    drawPts.push({ x: screenPts[0].x + nx * shift, y: screenPts[0].y + ny * shift });
                    drawPts.push({ x: screenPts[1].x + nx * shift, y: screenPts[1].y + ny * shift });
                } else {
                    var diagShift = (shift !== 0) ? (shift * 0.75) : 0;
                    for (var di = 0; di < screenPts.length; di++) {
                        drawPts.push({
                            x: screenPts[di].x + diagShift,
                            y: screenPts[di].y + diagShift
                        });
                    }
                }

                var isSelfTraj = (item.task_source === TASK_SOURCE_SELF);
                var strokeColor = isSelfTraj ? COLOR_SELF : COLOR_PES;
                var markerId = isSelfTraj ? 'url(#arrow-self)' : 'url(#arrow-pes)';

                // 逐点拼接完整 SVG 折线，并选最长直线段的中点放置轨迹浮标（避开拐点圆点）
                var pathParts = ['M ' + drawPts[0].x + ' ' + drawPts[0].y];
                var bestSegLen = -1;
                var labelX = (drawPts[0].x + drawPts[drawPts.length - 1].x) / 2;
                var labelY = (drawPts[0].y + drawPts[drawPts.length - 1].y) / 2;
                for (var si = 1; si < drawPts.length; si++) {
                    var prev = drawPts[si - 1];
                    var curr = drawPts[si];
                    pathParts.push('L ' + curr.x + ' ' + curr.y);
                    var segDx = curr.x - prev.x;
                    var segDy = curr.y - prev.y;
                    var segLen = Math.sqrt(segDx * segDx + segDy * segDy);
                    if (segLen > bestSegLen) {
                        bestSegLen = segLen;
                        labelX = (prev.x + curr.x) / 2;
                        labelY = (prev.y + curr.y) / 2;
                    }
                }
                var pathD = pathParts.join(' ');

                // 白色柔和外描边增强轨迹在网格边框上的清晰度
                overlay.appendChild(createSvgEl('path', {
                    d: pathD,
                    fill: 'none',
                    stroke: 'rgba(255,255,255,0.92)',
                    'stroke-width': '7.5',
                    'stroke-linecap': 'round',
                    'stroke-linejoin': 'round'
                }));

                var lineAttrs = {
                    d: pathD,
                    fill: 'none',
                    stroke: strokeColor,
                    'stroke-width': '3.8',
                    'stroke-linecap': 'round',
                    'stroke-linejoin': 'round',
                    'marker-end': markerId
                };
                if (isSelfTraj) {
                    lineAttrs['stroke-dasharray'] = '9,5';
                }
                overlay.appendChild(createSvgEl('path', lineAttrs));

                // 起点圆点、中间换向拐点空心圆点、终点靶圈
                var startDraw = drawPts[0];
                var endDraw = drawPts[drawPts.length - 1];
                overlay.appendChild(createSvgEl('circle', {
                    cx: startDraw.x, cy: startDraw.y, r: '5',
                    fill: strokeColor, stroke: '#ffffff', 'stroke-width': '2'
                }));
                for (var ki = 1; ki < drawPts.length - 1; ki++) {
                    overlay.appendChild(createSvgEl('circle', {
                        cx: drawPts[ki].x, cy: drawPts[ki].y, r: '4.2',
                        fill: '#ffffff', stroke: strokeColor, 'stroke-width': '2.2'
                    }));
                }
                overlay.appendChild(createSvgEl('circle', {
                    cx: endDraw.x, cy: endDraw.y, r: '7',
                    fill: 'none', stroke: strokeColor, 'stroke-width': '2.5'
                }));

                // 轨迹圆角浮标：居中嵌于轨迹线中轴，避开顶部车标与底部转弯道坐标
                var labelText = (item.is_self ? '本车#' : '车#') + item.board_id +
                    (isSelfTraj ? '·自主' : '·PES');
                var textBgWidth = Math.max(66, labelText.length * 8.5 + 14);
                overlay.appendChild(createSvgEl('rect', {
                    x: labelX - textBgWidth / 2,
                    y: labelY - 9,
                    width: textBgWidth,
                    height: 18,
                    rx: '9',
                    fill: strokeColor,
                    stroke: '#ffffff',
                    'stroke-width': '1.5',
                    opacity: '0.96'
                }));
                var textEl = createSvgEl('text', {
                    x: labelX,
                    y: labelY + 4,
                    fill: '#ffffff',
                    'font-size': '10.5',
                    'font-weight': '700',
                    'text-anchor': 'middle'
                });
                textEl.textContent = labelText;
                overlay.appendChild(textEl);
            }
        }

        renderFleetPanel();
    }

    // 渲染库位与巷道底图网格（带 X/Y 坐标标尺，仅在文件版本或楼层变化时重建 DOM）
    function renderBaseGrid(force) {
        if (!grid) return;
        var layer = getDisplayLayer();
        var vehicles = getVehiclesForLayer(layer);
        var hasCsv = !!(lastMapData && lastMapData.status === 'success' &&
            Array.isArray(lastMapData.points) && lastMapData.points.length > 0 &&
            (layer === null || lastMapData.layer === layer));

        var points = [];
        var usingSynthetic = false;

        if (hasCsv) {
            points = lastMapData.points.slice();
        } else {
            points = buildSyntheticPoints(layer, vehicles);
            usingSynthetic = points.length > 0;
        }

        if (!points.length) {
            if (lastRenderKey !== 'empty') {
                grid.innerHTML = '';
                cells = Object.create(null);
                xyCells = Object.create(null);
                lastRenderKey = 'empty';
            }
            lastLayerStats = null;
            clearOverlay();
            renderFleetPanel();
            return;
        }

        var renderKey = hasCsv
            ? ('csv:' + lastMapData.version + ':' + lastMapData.layer)
            : ('syn:' + layer + ':' + points.map(function (p) { return p.code; }).join(','));

        if (!force && renderKey === lastRenderKey && Object.keys(xyCells).length > 0) {
            renderFleetOverlay();
            return;
        }

        var rows = Array.from(new Set(points.map(function (point) { return point.x; })))
            .sort(function (a, b) { return a - b; });
        var columns = Array.from(new Set(points.map(function (point) { return point.y; })))
            .sort(function (a, b) { return a - b; });
        var rowIndex = Object.create(null);
        var columnIndex = Object.create(null);
        rows.forEach(function (value, index) { rowIndex[value] = index + 2; });
        columns.forEach(function (value, index) { columnIndex[value] = index + 2; });

        // 统计哪些 X 行全为转弯主道（junction=1），用于高亮行标
        var rowStats = Object.create(null);
        for (var pi = 0; pi < points.length; pi++) {
            var pt = points[pi];
            if (!rowStats[pt.x]) rowStats[pt.x] = { total: 0, aisle: 0 };
            rowStats[pt.x].total++;
            if (pt.junction === 1) rowStats[pt.x].aisle++;
        }

        var fragment = document.createDocumentFragment();
        cells = Object.create(null);
        xyCells = Object.create(null);

        // 左上角 X / Y 轴标识
        var corner = document.createElement('div');
        corner.className = 'map-axis-corner';
        corner.style.gridRow = 1;
        corner.style.gridColumn = 1;
        corner.textContent = 'X\\Y';
        fragment.appendChild(corner);

        // 顶部 Y 轴列标 (Y1 .. Y13)
        columns.forEach(function (yVal) {
            var colHead = document.createElement('div');
            colHead.className = 'map-axis-col';
            colHead.style.gridRow = 1;
            colHead.style.gridColumn = columnIndex[yVal];
            colHead.textContent = 'Y' + yVal;
            fragment.appendChild(colHead);
        });

        // 左侧 X 轴行标 (X1 .. X5)
        rows.forEach(function (xVal) {
            var rowHead = document.createElement('div');
            var rs = rowStats[xVal];
            var isAisleRow = !!(rs && rs.total > 0 && rs.aisle === rs.total);
            rowHead.className = 'map-axis-row' + (isAisleRow ? ' is-aisle-row' : '');
            rowHead.style.gridRow = rowIndex[xVal];
            rowHead.style.gridColumn = 1;
            rowHead.textContent = 'X' + xVal;
            rowHead.title = isAisleRow ? ('第 ' + xVal + ' 排（转弯主道）') : ('第 ' + xVal + ' 排（货位排）');
            fragment.appendChild(rowHead);
        });

        // 逐格构建点位卡片
        points.forEach(function (point) {
            var cell = document.createElement('div');
            var codeSpan = document.createElement('span');
            var subSpan = document.createElement('span');
            cell.className = 'heatmap-cell';

            var isAisle = (point.junction === 1);
            var isNonLoc = (point.location === 0);
            var roleLabel = isAisle ? '转弯主道' : (isNonLoc ? '非货位/通道' : '可放货位');

            if (point.synthetic) {
                cell.classList.add('cell-synthetic');
            } else if (point.state === 2) {
                cell.classList.add('position-state-occupied');
                cell.setAttribute('data-state-label', '有货');
                subSpan.textContent = point.pallet_id ? point.pallet_id : '已占用';
            } else if (point.state === 1) {
                cell.classList.add('position-state-reserved');
                cell.setAttribute('data-state-label', '预约');
                subSpan.textContent = point.pallet_id ? point.pallet_id : '预约中';
            } else if (isAisle) {
                cell.classList.add('cell-aisle');
            } else if (isNonLoc) {
                cell.classList.add('cell-nonloc');
                subSpan.textContent = '非货位';
            }

            cell.style.gridRow = rowIndex[point.x];
            cell.style.gridColumn = columnIndex[point.y];
            codeSpan.className = 'heatmap-code';
            codeSpan.textContent = point.code;
            subSpan.className = 'heatmap-sub';

            if (point.synthetic) {
                cell.title = point.code + ' | 临时网格（未加载 position_data.csv）';
            } else {
                var tips = [point.code, roleLabel];
                if (point.state === 2) tips.push('状态：有货');
                else if (point.state === 1) tips.push('状态：预约中');
                else if (!isAisle && !isNonLoc) tips.push('状态：空闲');
                if (point.pallet_id) tips.push('托盘：' + point.pallet_id);
                if (point.distance_x !== null && point.distance_x !== undefined) {
                    tips.push('坐标：X=' + point.distance_x + 'mm, Y=' + point.distance_y + 'mm');
                }
                cell.title = tips.join(' | ');
            }

            cell.appendChild(codeSpan);
            if (subSpan.textContent) {
                cell.appendChild(subSpan);
            }
            fragment.appendChild(cell);
            cells[point.code] = cell;
            xyCells[point.x + '/' + point.y] = cell;
        });

        grid.innerHTML = '';
        grid.style.gridTemplateColumns = '38px repeat(' + Math.max(1, columns.length) + ', 86px)';
        grid.style.gridTemplateRows = '24px repeat(' + Math.max(1, rows.length) + ', 62px)';
        grid.appendChild(fragment);
        lastRenderKey = renderKey;
        lastLayerStats = computeLayerStats(
            points,
            hasCsv ? lastMapData.layer : layer,
            usingSynthetic,
            hasCsv ? lastMapData.updated_at : 0
        );

        renderFleetOverlay();
    }

    // 周期拉取 /heatmap_data 点位数据（1s 一次，避免并发堆积）
    function refreshMap(force) {
        if (!active || (mapRequest && !force)) return;
        var id = ++mapRequestId;
        if (mapRequest) mapRequest.abort();
        var xhr = new XMLHttpRequest();
        mapRequest = xhr;
        if (force) setStatus('正在加载地图数据…', false);

        xhr.onload = function () {
            if (!active || id !== mapRequestId) return;
            mapRequest = null;
            try {
                var data = JSON.parse(xhr.responseText);
                if (xhr.status !== 200 || data.status !== 'success') {
                    lastMapData = null;
                    setStatus((data && data.msg) || '地图加载失败', true);
                    updateLayerSelect(knownLayers, getDisplayLayer());
                    renderBaseGrid(false);
                    return;
                }
                lastMapData = data;
                if (selectedLayer === null || (!followSelfLayer && data.layers.indexOf(selectedLayer) === -1)) {
                    selectedLayer = data.layer;
                }
                updateLayerSelect(data.layers, selectedLayer !== null ? selectedLayer : data.layer);
                renderBaseGrid(force);
                setStatus(data.points.length ? '' : '当前没有可显示的点位', false);
            } catch (error) {
                setStatus('地图数据解析失败', true);
            }
        };

        xhr.onerror = xhr.ontimeout = function () {
            if (!active || id !== mapRequestId) return;
            mapRequest = null;
            setStatus('地图请求失败，等待下次刷新', true);
        };

        xhr.timeout = 5000;
        xhr.open('GET', '/heatmap_data?' +
            (selectedLayer === null ? '' : 'layer=' + encodeURIComponent(String(selectedLayer)) + '&') +
            't=' + Date.now(), true);
        xhr.send();
    }

    // 周期拉取 /fleet_state 同层多车状态（400ms 一次）；勾选“跟随本车楼层”时换层自动切图
    function refreshFleet(force) {
        if (!active || (fleetRequest && !force)) return;
        var id = ++fleetRequestId;
        if (fleetRequest) fleetRequest.abort();
        var xhr = new XMLHttpRequest();
        fleetRequest = xhr;

        xhr.onload = function () {
            if (!active || id !== fleetRequestId) return;
            fleetRequest = null;
            try {
                var data = JSON.parse(xhr.responseText);
                fleetData = data;

                var prevLayer = selectedLayer;
                if (followSelfLayer && data && data.active_layer > 0 && data.active_layer !== selectedLayer) {
                    selectedLayer = data.active_layer;
                    lastRenderKey = null;
                    updateLayerSelect(knownLayers, selectedLayer);
                    refreshMap(true);
                    renderFleetPanel();
                    return;
                }

                updateLayerSelect(knownLayers, getDisplayLayer());
                if (prevLayer === selectedLayer) {
                    renderBaseGrid(false);
                }
            } catch (error) {
                // 忽略单帧解析异常，等待下次 400ms 刷新
            }
        };

        xhr.onerror = xhr.ontimeout = function () {
            if (!active || id !== fleetRequestId) return;
            fleetRequest = null;
        };

        xhr.timeout = 2000;
        xhr.open('GET', '/fleet_state?t=' + Date.now(), true);
        xhr.send();
    }

    function close() {
        active = false;
        mapRequestId++;
        fleetRequestId++;
        if (mapTimer !== null) clearInterval(mapTimer);
        if (fleetTimer !== null) clearInterval(fleetTimer);
        mapTimer = null;
        fleetTimer = null;
        if (mapRequest) mapRequest.abort();
        if (fleetRequest) fleetRequest.abort();
        mapRequest = null;
        fleetRequest = null;
    }

    if (layerSelect) {
        layerSelect.onchange = function () {
            var nextLayer = Number(layerSelect.value);
            if (isNaN(nextLayer) || nextLayer <= 0) return;
            selectedLayer = nextLayer;
            if (fleetData && fleetData.active_layer > 0 && nextLayer !== fleetData.active_layer) {
                followSelfLayer = false;
                if (followCheckbox) followCheckbox.checked = false;
            }
            lastRenderKey = null;
            grid.innerHTML = '';
            cells = Object.create(null);
            xyCells = Object.create(null);
            clearOverlay();
            renderFleetPanel();
            refreshMap(true);
        };
    }

    if (refreshBtn) {
        refreshBtn.onclick = function () {
            refreshMap(true);
            refreshFleet(true);
        };
    }

    if (followCheckbox) {
        followCheckbox.onchange = function () {
            followSelfLayer = !!followCheckbox.checked;
            if (followSelfLayer && fleetData && fleetData.active_layer > 0 &&
                fleetData.active_layer !== selectedLayer) {
                selectedLayer = fleetData.active_layer;
                lastRenderKey = null;
                refreshMap(true);
            }
        };
    }

    return {
        open: function () {
            close();
            active = true;
            refreshFleet(true);
            refreshMap(true);
            mapTimer = setInterval(function () { refreshMap(false); }, MAP_POLL_MS);
            fleetTimer = setInterval(function () { refreshFleet(false); }, FLEET_POLL_MS);
        },
        close: close,
        updateVehicle: function (all) {
            if (!all || all.length < 103) return;
            var tx = Number(all[100]) || 0;
            var ty = Number(all[101]) || 0;
            var tz = Number(all[102]) || 0;
            if (!tx && !ty && !tz && all.length >= 153) {
                tx = Number(all[150]) || 0;
                ty = Number(all[151]) || 0;
                tz = Number(all[152]) || 0;
            }
            tcpVehicle = {
                x: tx,
                y: ty,
                z: tz,
                battery_pct: all.length > 50 ? (Number(all[50]) || 0) : 0,
                is_charging: all.length > 42 && Number(all[42]) === 1,
                has_error: all.length > 44 && Number(all[44]) === 1,
                car_state: (all.length > 44 && Number(all[44]) === 1) ? 5 : ((all.length > 30 && Number(all[30]) === 1) ? 1 : 4),
                car_state_label: (all.length > 44 && Number(all[44]) === 1) ? '异常' : ((all.length > 30 && Number(all[30]) === 1) ? '自动' : '手动')
            };
            if (!active) return;
            if (!fleetData || fleetData.status !== 'success') {
                renderFleetOverlay();
            }
        }
    };
})();
