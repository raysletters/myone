// ==UserScript==
// @name         華強買瓜
// @namespace    http://tampermonkey.net
// @version      2.7
// @description  可拖拽可折叠面板｜三角推算/姿態修正(pose反推) 頁籤切換｜姿態修正三按鈕：姿態/XY/Z分別修正｜僅鎖AB參數
// @author       AI助手
// @match        *://*.bstai.top/*
// @grant        unsafeWindow
// @run-at       document-end
// ==/UserScript==

(function() {
    'use strict';

    let editor = null;

    // 等待编辑器挂载
    const initTimer = setInterval(() => {
        if (unsafeWindow.editor) {
            editor = unsafeWindow.editor;
            clearInterval(initTimer);
            console.log('%c[3D Automation]%c 編輯器 API 注入成功！', 'color: #00ff00; font-weight: bold;', 'color: #fff;');
            createControlPanel();
        }
    }, 1000);

    // 工具：页面显示帧号转内部索引
    function frameNumToIdx(num) {
        return parseInt(num, 10) - 1;
    }
    // 工具：解析逗号帧文本 → 索引数组
    function parseFrameList(text) {
        if (!text.trim()) return [];
        return text.split(',')
            .map(s => frameNumToIdx(s.trim()))
            .filter(n => !isNaN(n) && n >= 0);
    }

    // ====================== pose 反推算法工具（零依賴）======================
    // 4x4 剛體變換，存成 {r: 3x3, t: [x,y,z]}
    function _ppMat4FromArr(arr) {
        return {
            r: [arr[0].slice(0,3), arr[1].slice(0,3), arr[2].slice(0,3)],
            t: [arr[0][3], arr[1][3], arr[2][3]]
        };
    }
    function _ppMat4Mul(A, B) {
        const R = [[0,0,0],[0,0,0],[0,0,0]];
        for (let i=0;i<3;i++) for (let j=0;j<3;j++) {
            let s=0; for (let k=0;k<3;k++) s += A.r[i][k]*B.r[k][j];
            R[i][j]=s;
        }
        const T = [0,0,0];
        for (let i=0;i<3;i++) {
            let s=A.t[i]; for (let k=0;k<3;k++) s += A.r[i][k]*B.t[k];
            T[i]=s;
        }
        return {r:R, t:T};
    }
    function _ppMat4Invert(A) {
        // 剛體變換逆：R^-1 = R^T，t_inv = -R^T × t
        const R = [
            [A.r[0][0], A.r[1][0], A.r[2][0]],
            [A.r[0][1], A.r[1][1], A.r[2][1]],
            [A.r[0][2], A.r[1][2], A.r[2][2]]
        ];
        const T = [
            -(R[0][0]*A.t[0]+R[0][1]*A.t[1]+R[0][2]*A.t[2]),
            -(R[1][0]*A.t[0]+R[1][1]*A.t[1]+R[1][2]*A.t[2]),
            -(R[2][0]*A.t[0]+R[2][1]*A.t[1]+R[2][2]*A.t[2])
        ];
        return {r:R, t:T};
    }
    function _ppRotMatToQuat(R) {
        const m00=R[0][0], m01=R[0][1], m02=R[0][2];
        const m10=R[1][0], m11=R[1][1], m12=R[1][2];
        const m20=R[2][0], m21=R[2][1], m22=R[2][2];
        const tr = m00+m11+m22;
        let qx,qy,qz,qw;
        if (tr > 0) {
            const s = 0.5/Math.sqrt(tr+1.0);
            qw = 0.25/s; qx = (m21-m12)*s; qy = (m02-m20)*s; qz = (m10-m01)*s;
        } else if (m00 > m11 && m00 > m22) {
            const s = 2.0*Math.sqrt(1.0+m00-m11-m22);
            qw = (m21-m12)/s; qx = 0.25*s; qy = (m01+m10)/s; qz = (m02+m20)/s;
        } else if (m11 > m22) {
            const s = 2.0*Math.sqrt(1.0+m11-m00-m22);
            qw = (m02-m20)/s; qx = (m01+m10)/s; qy = 0.25*s; qz = (m12+m21)/s;
        } else {
            const s = 2.0*Math.sqrt(1.0+m22-m00-m11);
            qw = (m10-m01)/s; qx = (m02+m20)/s; qy = (m12+m21)/s; qz = 0.25*s;
        }
        const n = Math.sqrt(qx*qx+qy*qy+qz*qz+qw*qw);
        return [qx/n, qy/n, qz/n, qw/n];
    }
    function _ppQuatToRotMat(q) {
        const x=q[0], y=q[1], z=q[2], w=q[3];
        return [
            [1-2*(y*y+z*z), 2*(x*y-w*z),   2*(x*z+w*y)],
            [2*(x*y+w*z),   1-2*(x*x+z*z), 2*(y*z-w*x)],
            [2*(x*z-w*y),   2*(y*z+w*x),   1-2*(x*x+y*y)]
        ];
    }
    // 用變換矩陣 T 旋轉 quaternion：q_new = T.r × R(q)
    function _ppApplyTransQuat(T, q) {
        const Rq = _ppQuatToRotMat(q);
        const R = [[0,0,0],[0,0,0],[0,0,0]];
        for (let i=0;i<3;i++) for (let j=0;j<3;j++) {
            let s=0; for (let k=0;k<3;k++) s += T.r[i][k]*Rq[k][j];
            R[i][j]=s;
        }
        return _ppRotMatToQuat(R);
    }

    // 构建控制面板（移除删除区域）
    function createControlPanel() {
        const panel = document.createElement('div');
        panel.id = 'tm-automation-panel';
        panel.style.cssText = `
            position: fixed; top: 60px; left: 20px; z-index: 99999;
            background: rgba(30, 30, 30, 0.95); color: #fff;
            border-radius: 8px; box-shadow: 0 4px 15px rgba(0,0,0,0.5);
            font-family: Arial, sans-serif; width: 280px; border: 1px solid #444;
            overflow: hidden; user-select: none;
        `;

        const getParam = (key, fallback) => localStorage.getItem('tm_3d_' + key) || fallback;
        // 读取上次面板位置、折叠状态
        const panelTop = getParam('panel_top', '60');
        const panelLeft = getParam('panel_left', '20');
        const panelCollapsed = getParam('panel_collapsed', 'false') === 'true';
        panel.style.top = panelTop + 'px';
        panel.style.left = panelLeft + 'px';

        panel.innerHTML = `
            <!-- 拖拽标题栏 -->
            <div id="tm-panel-header" style="
                padding:8px 12px; background:#1890ff; cursor:move; display:flex;
                justify-content:space-between; align-items:center; font-weight:bold; font-size:14px;
            ">
                <span>📐 三角形推算工具</span>
                <button id="tm-collapse-btn" style="
                    background:#0f75c9; border:none; color:#fff; width:22px; height:22px;
                    border-radius:3px; cursor:pointer; font-weight:bold;
                ">${panelCollapsed ? '+' : '-'}</button>
            </div>
            <!-- 可折叠内容容器 -->
            <div id="tm-panel-body" style="${panelCollapsed ? 'display:none;' : ''}">
                <!-- 頁籤切換條 -->
                <div style="display:flex; border-bottom:1px solid #444;">
                    <button id="tm_tab_calc" data-target="panel-calc" style="flex:1; background:#1890ff; color:#fff; border:none; padding:8px; cursor:pointer; font-weight:bold; font-size:13px;">📐 三角推算</button>
                    <button id="tm_tab_pose" data-target="panel-pose" style="flex:1; background:#444; color:#aaa; border:none; border-left:1px solid #555; padding:8px; cursor:pointer; font-weight:bold; font-size:13px;">🚀 姿態修正</button>
                </div>

                <!-- 三角推算頁籤 -->
                <div id="panel-calc" style="padding:15px; display:block;">
                    <div style="margin-bottom:8px;">
                        <label style="display:inline-block;width:90px;">主目標 ID:</label>
                        <input id="tm_tid" value="${getParam('tid', '839')}" style="width:140px; background:#333; color:#fff; border:1px solid #555; padding:2px 4px;">
                    </div>
                    <div style="margin-bottom:8px;">
                        <label style="display:inline-block;width:90px;">參考點 A ID:</label>
                        <input id="tm_refA" value="${getParam('refA', '1463')}" style="width:140px; background:#333; color:#fff; border:1px solid #555; padding:2px 4px;">
                    </div>
                    <div style="margin-bottom:8px;">
                        <label style="display:inline-block;width:90px;">參考點 B ID:</label>
                        <input id="tm_refB" value="${getParam('refB', '1466')}" style="width:140px; background:#333; color:#fff; border:1px solid #555; padding:2px 4px;">
                    </div>
                    <div style="margin-bottom:8px;">
                        <label style="display:inline-block;width:90px;">參考幀(頁面):</label>
                        <input id="tm_refFrame" type="number" value="${getParam('refFrame', '10')}" style="width:140px; background:#333; color:#fff; border:1px solid #555; padding:2px 4px;">
                        <div style="font-size:10px;color:#888;">輸入頁面數，內部自動-1</div>
                    </div>
                    <div style="margin-bottom:8px;">
                        <label style="display:inline-block;width:90px;">僅生成幀:</label>
                        <input id="tm_targetFrames" value="${getParam('targetFrames', '')}" placeholder="5,10,15" style="width:140px; background:#333; color:#fff; border:1px solid #555; padding:2px 4px;">
                        <div style="font-size:10px;color:#888;">留空=全部幀</div>
                    </div>
                    <div style="margin-bottom:12px;">
                        <label style="display:inline-block;width:90px;">排除幀:</label>
                        <input id="tm_excludeFrames" value="${getParam('excludeFrames', '')}" placeholder="3,7,14" style="width:140px; background:#333; color:#fff; border:1px solid #555; padding:2px 4px;">
                        <div style="font-size:10px;color:#888;">僅生成幀有值時無效</div>
                    </div>

                    <div style="display:flex; justify-content: space-between; margin-bottom: 8px;">
                        <button id="tm_btn_lock" style="width:48%; background:#555; color:#fff; border:none; padding:6px; border-radius:4px; cursor:pointer;">🔒 鎖定AB參數</button>
                        <button id="tm_btn_unlock" style="width:48%; background:#aa3333; color:#fff; border:none; padding:6px; border-radius:4px; cursor:pointer;">🔓 解鎖AB修改</button>
                    </div>
                    <button id="tm_btn_run" style="width:100%; background:#1890ff; color:#fff; border:none; padding:8px; border-radius:4px; font-weight:bold; cursor:pointer;">🚀 執行自動批量推算</button>
                </div>

                <!-- 姿態修正頁籤 -->
                <div id="panel-pose" style="padding:15px; display:none;">
                    <div style="margin-bottom:8px;">
                        <label style="display:inline-block;width:90px;">主目標 ID:</label>
                        <input id="tm_pose_tid" value="${getParam('pose_tid', getParam('tid', '839'))}" style="width:140px; background:#333; color:#fff; border:1px solid #555; padding:2px 4px;">
                    </div>
                    <div style="margin-bottom:8px;">
                        <label style="display:inline-block;width:90px;">黃金源幀(頁面):</label>
                        <input id="tm_pose_refFrame" type="number" value="${getParam('pose_refFrame', getParam('refFrame', '10'))}" style="width:140px; background:#333; color:#fff; border:1px solid #555; padding:2px 4px;">
                        <div style="font-size:10px;color:#888;">姿態以此幀為準投影到其他幀</div>
                    </div>
                    <div style="margin-bottom:8px;">
                        <label style="display:inline-block;width:90px;">僅修正幀:</label>
                        <input id="tm_pose_targetFrames" value="${getParam('pose_targetFrames', '')}" placeholder="5,10,15" style="width:140px; background:#333; color:#fff; border:1px solid #555; padding:2px 4px;">
                        <div style="font-size:10px;color:#888;">留空=除源幀外全部</div>
                    </div>
                    <div style="margin-bottom:8px;">
                        <label style="display:inline-block;width:90px;">排除幀:</label>
                        <input id="tm_pose_excludeFrames" value="${getParam('pose_excludeFrames', '')}" placeholder="3,7,14" style="width:140px; background:#333; color:#fff; border:1px solid #555; padding:2px 4px;">
                        <div style="font-size:10px;color:#888;">僅修正幀有值時無效；源幀自動跳過</div>
                    </div>
                    <div style="margin-bottom:12px;">
                        <label style="display:block; font-size:12px; color:#aaa; margin-bottom:4px;">選項：</label>
                        <label style="font-size:12px; margin-right:10px;"><input type="checkbox" id="tm_pose_skipMatch" ${getParam('pose_skipMatch', 'false') === 'true' ? 'checked' : ''}> 跳過已對齊幀(<0.5°/<0.05m)</label>
                    </div>
                    <div style="display:flex; gap:4px; margin-bottom:8px;">
                        <button id="tm_btn_run_pose" style="flex:1; background:#7a3; color:#fff; border:none; padding:8px; border-radius:4px; font-weight:bold; cursor:pointer;">姿態修正</button>
                        <button id="tm_btn_run_poseXY" style="flex:1; background:#1f6feb; color:#fff; border:none; padding:8px; border-radius:4px; font-weight:bold; cursor:pointer;">XY 修正</button>
                        <button id="tm_btn_run_poseZ" style="flex:1; background:#9333ea; color:#fff; border:none; padding:8px; border-radius:4px; font-weight:bold; cursor:pointer;">Z 修正</button>
                    </div>
                </div>

                <div id="tm_status" style="padding:8px; font-size:12px; color:#aaa; text-align:center; border-top:1px solid #444;">狀態: 待命</div>
            </div>
        `;

        document.body.appendChild(panel);

        // ========== 1. 折叠展开逻辑 ==========
        const header = document.getElementById('tm-panel-header');
        const bodyWrap = document.getElementById('tm-panel-body');
        const collapseBtn = document.getElementById('tm-collapse-btn');
        collapseBtn.onclick = () => {
            const isHide = bodyWrap.style.display === 'none';
            bodyWrap.style.display = isHide ? 'block' : 'none';
            collapseBtn.innerText = isHide ? '-' : '+';
            localStorage.setItem('tm_3d_panel_collapsed', String(!isHide));
        };

        // ========== 2. 拖拽移动逻辑（仅头部可拖） ==========
        let dragStartX, dragStartY, panelStartLeft, panelStartTop;
        header.onmousedown = (e) => {
            dragStartX = e.clientX;
            dragStartY = e.clientY;
            panelStartLeft = panel.offsetLeft;
            panelStartTop = panel.offsetTop;
            document.onmousemove = (ev) => {
                const dx = ev.clientX - dragStartX;
                const dy = ev.clientY - dragStartY;
                let newL = panelStartLeft + dx;
                let newT = panelStartTop + dy;
                // 边界限制，不会拖出屏幕外
                if(newL < 0) newL = 0;
                if(newT < 0) newT = 0;
                panel.style.left = newL + 'px';
                panel.style.top = newT + 'px';
            };
            document.onmouseup = () => {
                document.onmousemove = null;
                document.onmouseup = null;
                // 保存新位置
                localStorage.setItem('tm_3d_panel_left', panel.style.left.replace('px',''));
                localStorage.setItem('tm_3d_panel_top', panel.style.top.replace('px',''));
            };
        };

        // ========== 绑定原有输入框与按钮 ==========
        const inTid = document.getElementById('tm_tid');
        const inRefA = document.getElementById('tm_refA');
        const inRefB = document.getElementById('tm_refB');
        const inRefFrame = document.getElementById('tm_refFrame');
        const inTargetFrames = document.getElementById('tm_targetFrames');
        const inExcludeFrames = document.getElementById('tm_excludeFrames');

        const btnLock = document.getElementById('tm_btn_lock');
        const btnUnlock = document.getElementById('tm_btn_unlock');
        const btnRun = document.getElementById('tm_btn_run');
        const txtStatus = document.getElementById('tm_status');

        // 仅锁定AB输入框
        const setABInputDisabled = (disabled) => {
            inRefA.disabled = disabled;
            inRefB.disabled = disabled;
            const bg = disabled ? '#222' : '#333';
            const col = disabled ? '#777' : '#fff';
            inRefA.style.background = bg;
            inRefA.style.color = col;
            inRefB.style.background = bg;
            inRefB.style.color = col;
        };

        // 初始化锁定状态
        if(localStorage.getItem('tm_3d_lockedAB') === 'true') {
            setABInputDisabled(true);
            txtStatus.innerText = '狀態: AB參數已鎖定';
            txtStatus.style.color = '#52c41a';
        }

        // 锁定按钮：仅保存AB
        btnLock.onclick = () => {
            localStorage.setItem('tm_3d_refA', inRefA.value);
            localStorage.setItem('tm_3d_refB', inRefB.value);
            localStorage.setItem('tm_3d_lockedAB', 'true');
            setABInputDisabled(true);
            txtStatus.innerText = '狀態: AB參數儲存並鎖定！';
            txtStatus.style.color = '#52c41a';
        };
        // 解锁AB
        btnUnlock.onclick = () => {
            localStorage.setItem('tm_3d_lockedAB', 'false');
            setABInputDisabled(false);
            txtStatus.innerText = '狀態: 允許修改AB參數';
            txtStatus.style.color = '#faad14';
        };

        // 推算按钮逻辑
        btnRun.onclick = () => {
            txtStatus.innerText = '狀態: 計算中...';
            txtStatus.style.color = '#1890ff';

            const tid = inTid.value;
            const refA = inRefA.value;
            const refB = inRefB.value;
            const pageShowFrame = parseInt(inRefFrame.value, 10);
            const refFrameIdx = pageShowFrame - 1;

            const targetIdxList = parseFrameList(inTargetFrames.value);
            const excludeIdxList = parseFrameList(inExcludeFrames.value);

            if (isNaN(refFrameIdx) || refFrameIdx < 0) {
                txtStatus.innerText = '錯誤：參考幀輸入非法數字';
                txtStatus.style.color = '#f5222d';
                return;
            }

            // 保存所有参数
            localStorage.setItem('tm_3d_tid', tid);
            localStorage.setItem('tm_3d_refFrame', inRefFrame.value);
            localStorage.setItem('tm_3d_targetFrames', inTargetFrames.value);
            localStorage.setItem('tm_3d_excludeFrames', inExcludeFrames.value);

            try {
                const count = executeTriangleAlgorithm(tid, refA, refB, refFrameIdx, targetIdxList, excludeIdxList);
                if (count !== undefined) {
                    txtStatus.innerText = `推算完成！新增 ${count} 個框`;
                    txtStatus.style.color = '#52c41a';
                } else {
                    txtStatus.innerText = '錯誤: 缺少參考影格目標框！';
                    txtStatus.style.color = '#f5222d';
                }
            } catch (err) {
                console.error(err);
                txtStatus.innerText = '推算崩潰，查看主控台';
                txtStatus.style.color = '#f5222d';
            }
        };

        // ========== 頁籤切換邏輯 ==========
        const tabCalc = document.getElementById('tm_tab_calc');
        const tabPose = document.getElementById('tm_tab_pose');
        const panelCalc = document.getElementById('panel-calc');
        const panelPose = document.getElementById('panel-pose');
        const inputKeyMap = {
            tm_pose_tid: 'pose_tid',
            tm_pose_refFrame: 'pose_refFrame',
            tm_pose_targetFrames: 'pose_targetFrames',
            tm_pose_excludeFrames: 'pose_excludeFrames'
        };
        const poseInputs = [
            document.getElementById('tm_pose_tid'),
            document.getElementById('tm_pose_refFrame'),
            document.getElementById('tm_pose_targetFrames'),
            document.getElementById('tm_pose_excludeFrames')
        ];
        const poseSkipMatch = document.getElementById('tm_pose_skipMatch');

        function switchTab(which) {
            if (which === 'pose') {
                panelCalc.style.display = 'none';
                panelPose.style.display = 'block';
                tabCalc.style.background = '#444'; tabCalc.style.color = '#aaa';
                tabPose.style.background = '#7a3'; tabPose.style.color = '#fff';
            } else {
                panelCalc.style.display = 'block';
                panelPose.style.display = 'none';
                tabCalc.style.background = '#1890ff'; tabCalc.style.color = '#fff';
                tabPose.style.background = '#444'; tabPose.style.color = '#aaa';
            }
            localStorage.setItem('tm_3d_active_tab', which);
        }
        tabCalc.onclick = () => switchTab('calc');
        tabPose.onclick = () => switchTab('pose');
        switchTab(getParam('active_tab', 'calc'));

        // 持久化姿態頁籤的輸入
        poseInputs.forEach(inp => {
            if (!inp) return;
            inp.addEventListener('input', () => {
                const k = inputKeyMap[inp.id];
                if (k) localStorage.setItem('tm_3d_' + k, inp.value);
            });
        });
        poseSkipMatch.addEventListener('change', () => {
            localStorage.setItem('tm_3d_pose_skipMatch', poseSkipMatch.checked ? 'true' : 'false');
        });

        // ========== 姿態修正按鈕事件 ==========
        const btnRunPose = document.getElementById('tm_btn_run_pose');
        const btnRunPoseXY = document.getElementById('tm_btn_run_poseXY');
        const btnRunPoseZ = document.getElementById('tm_btn_run_poseZ');

        function runPosePropagation(mode, label) {
            txtStatus.innerText = `狀態: ${label} 中...`;
            txtStatus.style.color = '#1890ff';

            const tid = document.getElementById('tm_pose_tid').value.trim();
            const refFramePage = parseInt(document.getElementById('tm_pose_refFrame').value, 10) - 1;
            const targetIdxList = parseFrameList(document.getElementById('tm_pose_targetFrames').value);
            const excludeIdxList = parseFrameList(document.getElementById('tm_pose_excludeFrames').value);
            const skipMatch = poseSkipMatch.checked;

            if (!tid) { txtStatus.innerText = '錯誤：主目標 ID 不可空'; txtStatus.style.color = '#f5222d'; return; }
            if (isNaN(refFramePage) || refFramePage < 0) {
                txtStatus.innerText = '錯誤：黃金源幀非法'; txtStatus.style.color = '#f5222d'; return;
            }

            try {
                const r = executePosePropagation(tid, refFramePage, targetIdxList, excludeIdxList, {
                    skipExistQuatMatch: skipMatch,
                    mode: mode
                });
                if (r.error) {
                    txtStatus.innerText = '錯誤: ' + r.error;
                    txtStatus.style.color = '#f5222d';
                } else {
                    const missingTxt = r.missing.length ? `，缺標註幀:[${r.missing.join(',')}]` : '';
                    const errsTxt = r.errors.length ? `，錯誤 ${r.errors.length} (見控制台)` : '';
                    txtStatus.innerText = `${label}完成：修正 ${r.updated} 幀，跳過 ${r.skipped} 幀${missingTxt}${errsTxt}`;
                    txtStatus.style.color = r.errors.length ? '#faad14' : '#52c41a';
                    if (r.errors.length) console.log(`[${label}] errors:`, r.errors);
                }
            } catch (err) {
                console.error(err);
                txtStatus.innerText = `${label}崩潰，查看控制台`;
                txtStatus.style.color = '#f5222d';
            }
        }

        btnRunPose.onclick   = () => runPosePropagation('quat', '姿態修正');
        btnRunPoseXY.onclick = () => runPosePropagation('xy',   'XY 修正');
        btnRunPoseZ.onclick   = () => runPosePropagation('z',    'Z 修正');
    }

    // 三角形推算核心函数（完整保留）
    function executeTriangleAlgorithm(tid, refA, refB, refFrameIdx, targetIdxList, excludeIdxList) {
        tid = String(tid); refA = String(refA); refB = String(refB);

        const s = editor.state.getState();
        const dm = editor.dataManager;
        const tm = editor.trackingManager;
        const frames = s.frames;

        const firstAnn = dm.dataMap.get(frames[0].id).values().next().value;
        const Vector3 = firstAnn.position.constructor;
        const Quaternion = firstAnn.quaternion.constructor;
        const Euler = firstAnn.rotation.constructor;

        const srcA = tm.getAnnotationByTrackingId(frames[refFrameIdx].id, refA);
        const srcB = tm.getAnnotationByTrackingId(frames[refFrameIdx].id, refB);
        const srcT = tm.getAnnotationByTrackingId(frames[refFrameIdx].id, tid);

        if (!srcA || !srcB || !srcT) {
            console.log('參考影格缺少目標框');
            return undefined;
        }

        const vRef_src = srcB.position.clone().sub(srcA.position);
        const vTgt_src = srcT.position.clone().sub(srcA.position);

        const srcObj = s.object3D[refFrameIdx].find(o => o.property.trackingId === tid);
        if (!srcObj) {
            console.log('找不到 object3D');
            return undefined;
        }

        const newObject3D = JSON.parse(JSON.stringify(s.object3D));
        let n = 0;

        for (let i = 0; i < frames.length; i++) {
            if (tm.getAnnotationByTrackingId(frames[i].id, tid)) continue;

            let skipFrame = false;
            if (targetIdxList.length > 0) {
                if (!targetIdxList.includes(i)) skipFrame = true;
            } else {
                if (excludeIdxList.includes(i)) skipFrame = true;
            }
            if (skipFrame) continue;

            const a = tm.getAnnotationByTrackingId(frames[i].id, refA);
            const b = tm.getAnnotationByTrackingId(frames[i].id, refB);
            if (!a || !b) continue;

            const vRef_i = b.position.clone().sub(a.position);
            const q = new Quaternion().setFromUnitVectors(vRef_src.clone().normalize(), vRef_i.clone().normalize());

            const vTgt_i = vTgt_src.clone().applyQuaternion(q);
            const newPos = a.position.clone().add(vTgt_i);

            const newQuat = q.clone().multiply(srcT.quaternion);
            const euler = new Euler().setFromQuaternion(newQuat);

            const newBox = srcT.clone();
            newBox.position.copy(newPos);
            newBox.quaternion.copy(newQuat);
            newBox.scale.copy(srcT.scale);
            newBox.userData = { ...srcT.userData, frameId: frames[i].id };
            dm.addAnnotations(newBox, frames[i].id);

            newObject3D[i].push({
                id: newBox.uuid,
                psr: {
                    position: { x: newPos.x, y: newPos.y, z: newPos.z },
                    scale: { x: srcT.scale.x, y: srcT.scale.y, z: srcT.scale.z },
                    rotation: { x: euler.x, y: euler.y, z: euler.z }
                },
                property: { ...srcObj.property, frameId: frames[i].id }
            });
            n++;
        }

        editor.state.setState({ object3D: newObject3D });
        console.log('完成！為 ' + tid + ' 新增 ' + n + ' 個框（' + refA + '+' + refB + ' 三角形推算）');
        return n;
    }

    // ====================== pose 反推姿態傳播核心 ======================
    // 公式：
    //   E[k] = velo_pose_lidar[k] × inv(lidar2ego)        // ego(k) -> global
    //   T_k0tok = inv(E[k]) × E[k0]                         // ego(k0) -> ego(k)
    //   p_pred[k] = T_k0tok × p0                           // 位置預測
    //   q_pred[k] = R(T_k0tok) × R(q0)，再 normalize        // 姿態預測
    //
    // mode 控制修改範圍：
    //   'quat'   : 只寫 quaternion（XY/Z位置 不動）—預設
    //   'xy'     : 只寫 position.x/y（高程Z與姿態 不動）
    //   'z'      : 只寫 position.z（水平XY與姿態 不動）
    //   'all'    : 同時寫 position + quaternion
    function executePosePropagation(tid, refFrameIdx, targetIdxList, excludeIdxList, opts) {
        opts = opts || {};
        const mode = opts.mode || 'quat';            // 預設只修姿態
        const skipMatch = !!opts.skipExistQuatMatch;  // 與預測已接近則跳過
        // fixQuatOnly 為兼容舊呼叫保留，等同 mode='quat'
        const effMode = (opts.fixQuatOnly === false) ? 'all' : mode;

        const doQuat = (effMode === 'quat' || effMode === 'all');
        const doXY   = (effMode === 'xy'   || effMode === 'all');
        const doZ    = (effMode === 'z'    || effMode === 'all');

        tid = String(tid);
        const s = editor.state.getState();
        const dm = editor.dataManager;
        const tm = editor.trackingManager;
        const frames = s.frames;
        const N = frames.length;

        // 1. 從任一幀取 lioJson（平臺每幀都嵌入同一份）
        let lio = null;
        for (let i = 0; i < N; i++) {
            if (frames[i].lioJson) {
                try { lio = (typeof frames[i].lioJson === 'string') ? JSON.parse(frames[i].lioJson) : frames[i].lioJson; }
                catch (e) { /* 試下一幀 */ }
                if (lio) break;
            }
        }
        if (!lio || !lio.velo_pose_lidar || !lio.lidar2ego) {
            return { error: 'lioJson 取得失敗（缺 velo_pose_lidar 或 lidar2ego）' };
        }

        // 2. 構造 E[k] = V[k] × inv(L),  E_inv[k] = inv(E[k])
        const L = _ppMat4FromArr(lio.lidar2ego);
        const L_inv = _ppMat4Invert(L);
        const E = lio.velo_pose_lidar.map(m => _ppMat4Mul(_ppMat4FromArr(m), L_inv));
        const E_inv = E.map(e => _ppMat4Invert(e));

        // 3. 取源幀 srcT 的位姿
        const srcT = tm.getAnnotationByTrackingId(frames[refFrameIdx].id, tid);
        if (!srcT) {
            return { error: `源幀 idx=${refFrameIdx} 找不到 trackingId=${tid} 的標註` };
        }
        const srcQuat = srcT.quaternion;
        const q0 = srcQuat.toArray ? srcQuat.toArray() : [srcQuat.x, srcQuat.y, srcQuat.z, srcQuat.w];
        const p0 = srcT.position;
        const p0Arr = [p0.x, p0.y, p0.z];

        // 4. 準備 UI 拷貝
        const newObject3D = JSON.parse(JSON.stringify(s.object3D));
        const result = { updated: 0, skipped: 0, missing: [], errors: [] };

        // 5. 目標幀清單
        let targets = [];
        if (targetIdxList && targetIdxList.length > 0) {
            targets = targetIdxList.slice();
        } else if (excludeIdxList && excludeIdxList.length > 0) {
            for (let i = 0; i < N; i++) {
                if (i !== refFrameIdx && !excludeIdxList.includes(i)) targets.push(i);
            }
        } else {
            for (let i = 0; i < N; i++) if (i !== refFrameIdx) targets.push(i);
        }

        // 6. 對每個目標幀做投影
        for (let t = 0; t < targets.length; t++) {
            const k = targets[t];
            if (k === refFrameIdx) continue;
            if (k < 0 || k >= N) { result.errors.push(`frameIdx ${k} 越界`); continue; }

            const ann_k = tm.getAnnotationByTrackingId(frames[k].id, tid);
            if (!ann_k) { result.missing.push(k); continue; }

            try {
                // T_k0tok = inv(E[k]) × E[k0]
                const T = _ppMat4Mul(E_inv[k], E[refFrameIdx]);

                // 預測位置
                const p_pred = [
                    T.r[0][0]*p0Arr[0] + T.r[0][1]*p0Arr[1] + T.r[0][2]*p0Arr[2] + T.t[0],
                    T.r[1][0]*p0Arr[0] + T.r[1][1]*p0Arr[1] + T.r[1][2]*p0Arr[2] + T.t[1],
                    T.r[2][0]*p0Arr[0] + T.r[2][1]*p0Arr[1] + T.r[2][2]*p0Arr[2] + T.t[2]
                ];

                // 預測姿態
                let q_pred = null;
                if (doQuat) {
                    q_pred = _ppApplyTransQuat(T, q0);
                }

                // 「跳過已對齊」：按當前 mode 對應字段比對
                if (skipMatch) {
                    let alreadyClose = false;
                    if (doQuat && ann_k.quaternion) {
                        const qk = ann_k.quaternion.toArray ? ann_k.quaternion.toArray() : [ann_k.quaternion.x, ann_k.quaternion.y, ann_k.quaternion.z, ann_k.quaternion.w];
                        let d = Math.abs(q_pred[0]*qk[0]+q_pred[1]*qk[1]+q_pred[2]*qk[2]+q_pred[3]*qk[3]);
                        d = Math.min(1, Math.max(0, d));
                        const angDeg = 2 * Math.acos(d) * 180 / Math.PI;
                        if (angDeg >= 0.5) alreadyClose = false; else if (!doXY && !doZ) alreadyClose = true;
                    }
                    if (doXY) {
                        const dx = p_pred[0] - ann_k.position.x;
                        const dy = p_pred[1] - ann_k.position.y;
                        if (Math.sqrt(dx*dx + dy*dy) >= 0.05) alreadyClose = false; else if (!doQuat && !doZ) alreadyClose = true;
                    }
                    if (doZ) {
                        const dz = p_pred[2] - ann_k.position.z;
                        if (Math.abs(dz) >= 0.05) alreadyClose = false; else if (!doQuat && !doXY) alreadyClose = true;
                    }
                    if (alreadyClose) { result.skipped++; continue; }
                }

                // 寫入平台 annotation
                if (doXY) {
                    ann_k.position.x = p_pred[0];
                    ann_k.position.y = p_pred[1];
                }
                if (doZ) {
                    ann_k.position.z = p_pred[2];
                }
                if (doQuat) {
                    ann_k.quaternion.x = q_pred[0];
                    ann_k.quaternion.y = q_pred[1];
                    ann_k.quaternion.z = q_pred[2];
                    ann_k.quaternion.w = q_pred[3];
                    if (typeof ann_k.quaternion.normalize === 'function') {
                        ann_k.quaternion.normalize();
                    }
                }

                // 持久化
                dm.addAnnotations(ann_k, frames[k].id);

                // 同步 UI obj3D 的 psr
                const uiList = newObject3D[k];
                if (Array.isArray(uiList)) {
                    const uiObj = uiList.find(o => o && o.property && String(o.property.trackingId) === tid);
                    if (uiObj && uiObj.psr) {
                        if (doXY && uiObj.psr.position) {
                            uiObj.psr.position.x = ann_k.position.x;
                            uiObj.psr.position.y = ann_k.position.y;
                        }
                        if (doZ && uiObj.psr.position) {
                            uiObj.psr.position.z = ann_k.position.z;
                        }
                        if (doQuat && typeof ann_k.quaternion.toEuler === 'function') {
                            const e = ann_k.quaternion.toEuler();
                            if (uiObj.psr.rotation) {
                                uiObj.psr.rotation.x = e.x; uiObj.psr.rotation.y = e.y; uiObj.psr.rotation.z = e.z;
                            } else {
                                uiObj.psr.rotation = { x: e.x, y: e.y, z: e.z };
                            }
                        }
                    }
                }
                result.updated++;
            } catch (err) {
                result.errors.push(`frameIdx ${k}: ${err.message}`);
            }
        }

        editor.state.setState({ object3D: newObject3D });
        return result;
    }
})();