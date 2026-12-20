/*
 * RM65-6FB Multi-Tool Offline Google Blockly Workspace (Blockly v10.4.3)
 * Zero external dependencies — uses /static/vendor/blockly/media/ and sounds: false.
 */
(function (global) {
  'use strict';

  const DEFAULT_MEDIA = '/static/vendor/blockly/media/';
  const STEP_TYPE = 'STEP';

  const TOOL_LABELS = {
    auto: '自动识别',
    any: '不限',
    empty_quicklink: '空快换',
    suction_evs01: '吸盘',
    gripper_90d: '夹爪',
    screwdriver: '螺丝刀',
  };

  let workspace = null;
  let containerEl = null;
  let resizeObserver = null;
  let isLoading = false;
  let isDirty = false;
  let activeHighlightId = null;
  let lastSelectedId = null;
  let poseMap = Object.create(null); // blockId -> pose metadata object
  let callbacks = {
    onDirty: null,
    onSelect: null,
    onStepsChange: null,
  };
  let blocksDefined = false;
  let seqCounter = 1;

  function genId(prefix) {
    seqCounter += 1;
    const rand = Math.random().toString(36).slice(2, 7);
    return `${prefix}_${Date.now().toString(36)}_${seqCounter}_${rand}`;
  }

  function safeParseJson(str) {
    if (!str || typeof str !== 'string') return null;
    try {
      const obj = JSON.parse(str);
      return obj && typeof obj === 'object' ? obj : null;
    } catch (_) {
      return null;
    }
  }

  function formatXyzSummary(poseData) {
    if (!poseData) return '(未采点)';
    if (Array.isArray(poseData.tcp_mm) && poseData.tcp_mm.length === 3) {
      const vals = poseData.tcp_mm.map((v) => {
        const n = Number(v);
        return Number.isFinite(n) ? Math.round(n) : '--';
      });
      return `(${vals[0]}, ${vals[1]}, ${vals[2]} mm)`;
    }
    if (Array.isArray(poseData.joints_deg) && poseData.joints_deg.length === 6) {
      return `(J1:${Math.round(Number(poseData.joints_deg[0]) || 0)}°…)`;
    }
    if (Array.isArray(poseData.joints_rad) && poseData.joints_rad.length === 6) {
      return `(已存关节)`;
    }
    return '(未采点)';
  }

  function clonePoseData(raw) {
    if (!raw || typeof raw !== 'object') return null;
    const out = {};
    if (Array.isArray(raw.joints_rad) && raw.joints_rad.length === 6) {
      out.joints_rad = raw.joints_rad.map(Number);
    }
    if (Array.isArray(raw.joints_deg) && raw.joints_deg.length === 6) {
      out.joints_deg = raw.joints_deg.map(Number);
    }
    if (Array.isArray(raw.tcp_mm) && raw.tcp_mm.length === 3) {
      out.tcp_mm = raw.tcp_mm.map(Number);
    }
    if (Array.isArray(raw.quat) && raw.quat.length === 4) {
      out.quat = raw.quat.map(Number);
    }
    if (raw.tool_snapshot && typeof raw.tool_snapshot === 'object') {
      out.tool_snapshot = JSON.parse(JSON.stringify(raw.tool_snapshot));
    }
    if (raw.role) out.role = String(raw.role);
    if (raw.tool) out.tool = String(raw.tool);
    if (raw.task) out.task = String(raw.task);
    if (raw.has_pose === false) out.has_pose = false;
    else if (out.joints_rad || out.tcp_mm) out.has_pose = true;
    return Object.keys(out).length ? out : null;
  }

  function setBlockPoseInternal(block, poseData) {
    if (!block) return;
    const clean = clonePoseData(poseData);
    if (clean) {
      poseMap[block.id] = clean;
      block.data = JSON.stringify(clean);
    } else {
      delete poseMap[block.id];
      block.data = '';
    }
    updatePoseLabelOnBlock(block);
  }

  function getBlockPoseInternal(block) {
    if (!block) return null;
    if (poseMap[block.id]) return poseMap[block.id];
    const parsed = safeParseJson(block.data);
    if (parsed) {
      const clean = clonePoseData(parsed);
      if (clean) {
        poseMap[block.id] = clean;
        return clean;
      }
    }
    return null;
  }

  function updatePoseLabelOnBlock(block) {
    if (!block) return;
    if (block.type === 'rm_move_pose' || block.type === 'rm_screw_hole' || block.type === 'rm_screw_placeholder') {
      const field = block.getField('POSE_SUMMARY');
      if (field) {
        field.setValue(formatXyzSummary(getBlockPoseInternal(block)));
      }
    }
  }

  function syncPoseMapFromWorkspace() {
    if (!workspace) return;
    const nextMap = Object.create(null);
    const blocks = workspace.getAllBlocks(false);
    for (const b of blocks) {
      const parsed = safeParseJson(b.data);
      if (parsed) {
        const clean = clonePoseData(parsed);
        if (clean) {
          nextMap[b.id] = clean;
          continue;
        }
      }
      if (poseMap[b.id]) {
        nextMap[b.id] = poseMap[b.id];
        b.data = JSON.stringify(poseMap[b.id]);
      }
    }
    poseMap = nextMap;
    for (const b of blocks) {
      updatePoseLabelOnBlock(b);
    }
  }

  function defineBlocks() {
    if (blocksDefined) return;
    blocksDefined = true;

    const B = global.Blockly;

    // 1. Task Root (non-deletable start hat)
    B.Blocks.rm_task_root = {
      init: function () {
        this.appendDummyInput()
          .appendField('🚀 任务流程')
          .appendField(new B.FieldTextInput('未命名任务'), 'TASK_NAME');
        this.appendStatementInput('STEPS')
          .setCheck(STEP_TYPE)
          .appendField('顺序执行');
        this.setColour('#1e3a5f');
        this.setDeletable(false);
        this.setMovable(true);
        this.setTooltip('任务入口积木：将移动、吸盘、夹爪、停顿与保压监控积木拖入此处顺序执行。');
      },
    };

    // 2. Move Pose Block
    B.Blocks.rm_move_pose = {
      init: function () {
        this.appendDummyInput()
          .appendField('📍 移动到')
          .appendField(new B.FieldTextInput('CP1'), 'NAME')
          .appendField('·')
          .appendField(
            new B.FieldDropdown([
              ['关节S曲线', 'joint_scurve'],
              ['直线S曲线', 'linear_scurve'],
            ]),
            'MOTION'
          )
          .appendField('·')
          .appendField(new B.FieldCheckbox('TRUE'), 'STOP_AT')
          .appendField('到点停顿')
          .appendField('·')
          .appendField(new B.FieldLabelSerializable('(未采点)'), 'POSE_SUMMARY');
        this.setPreviousStatement(true, STEP_TYPE);
        this.setNextStatement(true, STEP_TYPE);
        this.setColour('#2563eb');
        this.setTooltip('移动到已示教的机械臂姿态。点击选中后可点「重采选中点」或「虚影定位」。');
      },
    };

    // 3. Suction Action Block
    B.Blocks.rm_suction_action = {
      init: function () {
        this.appendDummyInput()
          .appendField('🧲 吸盘')
          .appendField(
            new B.FieldDropdown([
              ['吸取', 'suck'],
              ['吹放', 'release'],
              ['停泵保压', 'stop'],
            ]),
            'ACTION'
          )
          .appendField('· 目标')
          .appendField(new B.FieldNumber(60, 1, 70, 1), 'TARGET_PCT')
          .appendField('% · 保压')
          .appendField(new B.FieldNumber(30, 0, 70, 1), 'MIN_PCT')
          .appendField('% · 超时')
          .appendField(new B.FieldNumber(3.0, 0.1, 25.5, 0.5), 'TIMEOUT_S')
          .appendField('s ·')
          .appendField(new B.FieldCheckbox('TRUE'), 'WAIT_DONE')
          .appendField('等待完成');
        this.setPreviousStatement(true, STEP_TYPE);
        this.setNextStatement(true, STEP_TYPE);
        this.setColour('#0891b2');
        this.setTooltip('控制钧舵吸盘 EVS01 吸取、吹气释放或停泵保压。');
      },
    };

    // 4. Gripper Action Block
    B.Blocks.rm_gripper_action = {
      init: function () {
        this.appendDummyInput()
          .appendField('🤏 夹爪')
          .appendField(
            new B.FieldDropdown([
              ['力控抓取', 'grasp'],
              ['张开', 'open'],
              ['移至位置', 'move'],
              ['闭合', 'close'],
            ]),
            'ACTION'
          )
          .appendField('· 力度')
          .appendField(new B.FieldNumber(40, 1, 100, 1), 'FORCE_PCT')
          .appendField('% · 速度')
          .appendField(new B.FieldNumber(40, 1, 100, 1), 'SPEED_PCT')
          .appendField('% · 位置')
          .appendField(new B.FieldNumber(0, 0, 90, 1), 'POS_MM')
          .appendField('mm ·')
          .appendField(new B.FieldCheckbox('TRUE'), 'WAIT_DONE')
          .appendField('等待完成');
        this.setPreviousStatement(true, STEP_TYPE);
        this.setNextStatement(true, STEP_TYPE);
        this.setColour('#7c3aed');
        this.setTooltip('控制知行夹爪 90D 执行力控抓取、全开、移至指定开度或闭合。');
      },
    };

    // 5. Dwell / Wait Block
    B.Blocks.rm_dwell = {
      init: function () {
        this.appendDummyInput()
          .appendField('⏱ 停顿等待')
          .appendField(new B.FieldNumber(1.0, 0, 60, 0.1), 'SECONDS')
          .appendField('秒');
        this.setPreviousStatement(true, STEP_TYPE);
        this.setNextStatement(true, STEP_TYPE);
        this.setColour('#d97706');
        this.setTooltip('在当前位置稳定停顿指定秒数。');
      },
    };

    // 6. Hold Guard C-wrapper Block
    B.Blocks.rm_hold_guard = {
      init: function () {
        this.appendDummyInput()
          .appendField('🛡️ 在')
          .appendField(
            new B.FieldDropdown([
              ['吸盘保压', 'suction_attached'],
              ['夹爪防掉落', 'gripper_grasped'],
            ]),
            'MONITOR'
          )
          .appendField('监控下执行');
        this.appendStatementInput('DO').setCheck(STEP_TYPE);
        this.appendDummyInput()
          .appendField('异常时')
          .appendField(
            new B.FieldDropdown([
              ['原地暂停', 'pause'],
              ['继续', 'continue'],
              ['原地暂停(兼容旧回起点)', 'return_start_abort'],
            ]),
            'ON_FAIL'
          );
        this.setPreviousStatement(true, STEP_TYPE);
        this.setNextStatement(true, STEP_TYPE);
        this.setColour('#b45309');
        this.setTooltip('在包裹的所有子步骤执行期间实时监控吸附/夹持状态，掉落时按策略处理。');
      },
    };

    // 7. Tool Change Block
    B.Blocks.rm_tool_change = {
      init: function () {
        this.appendDummyInput()
          .appendField('🔧 切换工具 →')
          .appendField(
            new B.FieldDropdown([
              ['自动识别', 'auto'],
              ['吸盘', 'suction_evs01'],
              ['夹爪', 'gripper_90d'],
              ['螺丝刀', 'screwdriver'],
              ['空快换', 'empty_quicklink'],
            ]),
            'TOOL_ID'
          );
        this.setPreviousStatement(true, STEP_TYPE);
        this.setNextStatement(true, STEP_TYPE);
        this.setColour('#059669');
        this.setTooltip('安全挂载并识别目标快换工具，或断开供电卸载至空快换。');
      },
    };

    // 8. Fixed-Sequence Screwdriver Hole Block (matches jetson_screw_proto.md §3 & §6.4)
    B.Blocks.rm_screw_hole = {
      init: function () {
        this.appendDummyInput()
          .appendField('🔩 拧螺丝孔')
          .appendField(new B.FieldTextInput('孔1'), 'NAME')
          .appendField('· 抬升')
          .appendField(new B.FieldNumber(50, 10, 200, 5), 'APPROACH_MM')
          .appendField('mm · 超时')
          .appendField(new B.FieldNumber(8, 1, 60, 0.5), 'TORQUE_TIMEOUT_S')
          .appendField('s ·')
          .appendField(new B.FieldCheckbox('FALSE'), 'STOP_AFTER')
          .appendField('末孔停机 ·')
          .appendField(new B.FieldLabelSerializable('(未采点)'), 'POSE_SUMMARY');
        this.setPreviousStatement(true, STEP_TYPE);
        this.setNextStatement(true, STEP_TYPE);
        this.setColour('#be123c');
        this.setTooltip('固定顺序自动打螺丝（纯位控+弹簧力控）：移至孔上方(+抬升mm) → 送钉不转(NEXT) → 垂直直线下探 → 孔底起转(ROTATE) → 等扭力到位信号(超时自动安全停转) → 保持高电平垂直抬升。');
      },
    };

    // 9. Explicit Screwdriver Safe Stop Block (call at safe retracted position)
    B.Blocks.rm_screwdriver_stop = {
      init: function () {
        this.appendDummyInput()
          .appendField('🔩 螺丝刀安全停止 (STOP · 请在安全位置执行)');
        this.setPreviousStatement(true, STEP_TYPE);
        this.setNextStatement(true, STEP_TYPE);
        this.setColour('#9f1239');
        this.setTooltip('发送 STOP 拉低 GPIO27 复位至首颗双脉冲状态。注意：扭力到位锁存期间拉低会触发自动送钉，务必在抬升后的安全位置执行。');
      },
    };

    // Legacy placeholder block kept registered only for backward compatibility with old files.
    B.Blocks.rm_screw_placeholder = {
      init: function () {
        this.appendDummyInput()
          .appendField('🔩 螺丝孔占位')
          .appendField(new B.FieldTextInput('孔1'), 'NAME')
          .appendField('（下探与扭力待后续接入）')
          .appendField(new B.FieldLabelSerializable('(未采点)'), 'POSE_SUMMARY');
        this.setPreviousStatement(true, STEP_TYPE);
        this.setNextStatement(true, STEP_TYPE);
        this.setColour('#be123c');
        this.setTooltip('旧版占位积木（保存或重开后会自动升级为「拧螺丝孔」积木）。');
      },
    };
  }

  function buildTheme() {
    const B = global.Blockly;
    return B.Theme.defineTheme('rm_dark', {
      base: B.Themes.Classic,
      blockStyles: {
        move_blocks: { colourPrimary: '#2563eb', colourSecondary: '#1d4ed8', colourTertiary: '#60a5fa' },
      },
      componentStyles: {
        workspaceBackgroundColour: '#0b1118',
        toolboxBackgroundColour: '#101824',
        toolboxForegroundColour: '#dbeafe',
        flyoutBackgroundColour: '#141e2c',
        flyoutForegroundColour: '#e2e8f0',
        flyoutOpacity: 0.96,
        scrollbarColour: '#334155',
        scrollbarOpacity: 0.75,
        insertionMarkerColour: '#38bdf8',
        insertionMarkerOpacity: 0.45,
        cursorColour: '#fbbf24',
      },
      fontStyle: {
        family: '-apple-system, BlinkMacSystemFont, "Segoe UI", "PingFang SC", "Microsoft YaHei", sans-serif',
        weight: '600',
        size: 12,
      },
      startHats: true,
    });
  }

  function buildToolbox() {
    return {
      kind: 'flyoutToolbox',
      contents: [
        { kind: 'label', text: '── 运动与点位 ──' },
        { kind: 'block', type: 'rm_move_pose' },
        { kind: 'block', type: 'rm_dwell' },
        { kind: 'label', text: '── 末端工具动作 ──' },
        { kind: 'block', type: 'rm_suction_action' },
        { kind: 'block', type: 'rm_gripper_action' },
        { kind: 'block', type: 'rm_screw_hole' },
        { kind: 'block', type: 'rm_screwdriver_stop' },
        { kind: 'block', type: 'rm_tool_change' },
        { kind: 'label', text: '── 过程安全监护 ──' },
        { kind: 'block', type: 'rm_hold_guard' },
      ],
    };
  }

  function ensureRootBlock(taskName) {
    if (!workspace) return null;
    const roots = workspace.getBlocksByType('rm_task_root', false);
    if (roots.length > 0) {
      const root = roots[0];
      root.setDeletable(false);
      // Remove duplicate accidental roots if any
      for (let i = 1; i < roots.length; i++) {
        try {
          roots[i].setDeletable(true);
          roots[i].dispose(false);
        } catch (_) {}
      }
      if (typeof taskName === 'string') {
        root.setFieldValue(taskName || '未命名任务', 'TASK_NAME');
      }
      return root;
    }
    const root = workspace.newBlock('rm_task_root');
    root.setFieldValue(taskName || '未命名任务', 'TASK_NAME');
    root.initSvg();
    root.render();
    root.moveBy(28, 22);
    return root;
  }

  function getSelectedStepMeta() {
    if (!workspace || !lastSelectedId) return null;
    const b = workspace.getBlockById(lastSelectedId);
    if (!b) return null;
    const pose = getBlockPoseInternal(b);
    const meta = {
      id: b.id,
      type: b.type,
      hasPose: !!(pose && Array.isArray(pose.joints_rad) && pose.joints_rad.length === 6),
      pose: pose ? clonePoseData(pose) : null,
      supportsPose: b.type === 'rm_move_pose' || b.type === 'rm_screw_hole' || b.type === 'rm_screw_placeholder',
      deletable: b.isDeletable(),
      name: '',
      motion_type: 'joint_scurve',
    };
    if (b.type === 'rm_move_pose') {
      meta.name = String(b.getFieldValue('NAME') || 'CP');
      meta.motion_type = String(b.getFieldValue('MOTION') || 'joint_scurve');
      meta.stop_at_point = b.getFieldValue('STOP_AT') === 'TRUE';
    } else if (b.type === 'rm_screw_hole' || b.type === 'rm_screw_placeholder') {
      meta.name = String(b.getFieldValue('NAME') || '孔1');
    } else if (b.type === 'rm_task_root') {
      meta.name = String(b.getFieldValue('TASK_NAME') || '');
    } else {
      meta.name = b.type;
    }
    return meta;
  }

  function notifySelection(blockId) {
    lastSelectedId = blockId || null;
    if (typeof callbacks.onSelect === 'function') {
      callbacks.onSelect(lastSelectedId, getSelectedStepMeta());
    }
  }

  function withEventsDisabled(fn) {
    const B = global.Blockly;
    const prevLoading = isLoading;
    isLoading = true;
    const hasEv = !!(B && B.Events && typeof B.Events.disable === 'function' && typeof B.Events.enable === 'function');
    if (hasEv) B.Events.disable();
    try {
      return fn();
    } finally {
      if (hasEv) B.Events.enable();
      isLoading = prevLoading;
    }
  }

  function attachListeners() {
    const B = global.Blockly;
    workspace.addChangeListener((event) => {
      if (!event) return;
      if (event.type === B.Events.SELECTED) {
        notifySelection(event.newElementId || null);
        return;
      }
      if (event.type === B.Events.CLICK) {
        notifySelection(event.blockId || null);
        return;
      }
      if (isLoading || event.isUiEvent) return;

      // Ignore display-only summary / task-title field updates.
      if (event.type === B.Events.BLOCK_CHANGE && event.element === 'field' &&
          (event.name === 'POSE_SUMMARY' || event.name === 'TASK_NAME')) {
        return;
      }

      // Ignore pure visual canvas drags that do not change parent/input topology.
      if (event.type === B.Events.BLOCK_MOVE) {
        const sameParent = (event.oldParentId || null) === (event.newParentId || null);
        const sameInput = (event.oldInputName || null) === (event.newInputName || null);
        if (sameParent && sameInput) return;
      }

      const dirtyTypes = new Set([
        B.Events.BLOCK_CHANGE,
        B.Events.BLOCK_CREATE,
        B.Events.BLOCK_DELETE,
        B.Events.BLOCK_MOVE,
      ]);
      if (dirtyTypes.has(event.type)) {
        if (event.type === B.Events.BLOCK_CREATE) {
          // Ensure pasted/duplicated pose blocks sync poseMap immediately
          const created = workspace.getBlockById(event.blockId);
          if (created && created.data) {
            const p = safeParseJson(created.data);
            if (p) poseMap[created.id] = clonePoseData(p);
            updatePoseLabelOnBlock(created);
          }
        }
        if (event.type === B.Events.BLOCK_DELETE && Array.isArray(event.ids)) {
          for (const id of event.ids) delete poseMap[id];
          if (lastSelectedId && event.ids.includes(lastSelectedId)) {
            notifySelection(null);
          }
        }
        markDirty();
        if (typeof callbacks.onStepsChange === 'function') {
          callbacks.onStepsChange(exportToSteps());
        }
      }
    });
  }

  function injectCssOnce() {
    if (document.getElementById('rm-blockly-style')) return;
    const st = document.createElement('style');
    st.id = 'rm-blockly-style';
    st.textContent = `
      .blocklyTreeLabel { font-size: 12px !important; }
      .blocklyFlyoutLabelText { fill: #93c5fd !important; font-size: 11.5px !important; font-weight: 700 !important; }
      .blocklyMainBackground { stroke: #1e293b !important; }
      .blocklySvg { background-color: #0b1118 !important; }
      g.rm-block-active > path.blocklyPath {
        stroke: #4ade80 !important;
        stroke-width: 3.5px !important;
        filter: drop-shadow(0 0 8px rgba(74, 222, 128, 0.85));
      }
    `;
    document.head.appendChild(st);
  }

  function init(containerOrId, opts = {}) {
    if (!global.Blockly) {
      throw new Error('Blockly 未加载：请检查 /static/vendor/blockly/blockly_compressed.js');
    }
    injectCssOnce();
    defineBlocks();
    callbacks = {
      onDirty: typeof opts.onDirty === 'function' ? opts.onDirty : null,
      onSelect: typeof opts.onSelect === 'function' ? opts.onSelect : null,
      onStepsChange: typeof opts.onStepsChange === 'function' ? opts.onStepsChange : null,
    };
    containerEl = typeof containerOrId === 'string'
      ? document.getElementById(containerOrId)
      : containerOrId;
    if (!containerEl) {
      throw new Error('Blockly 容器未找到');
    }

    if (workspace) {
      try { workspace.dispose(); } catch (_) {}
      workspace = null;
    }

    const B = global.Blockly;
    workspace = B.inject(containerEl, {
      toolbox: buildToolbox(),
      theme: buildTheme(),
      renderer: 'zelos',
      media: opts.media || DEFAULT_MEDIA,
      sounds: false,
      trashcan: true,
      grid: {
        spacing: 24,
        length: 2,
        colour: '#1e293b',
        snap: true,
      },
      zoom: {
        controls: true,
        wheel: true,
        startScale: 0.9,
        maxScale: 1.6,
        minScale: 0.45,
        scaleSpeed: 1.12,
      },
      move: {
        scrollbars: { horizontal: true, vertical: true },
        drag: true,
        wheel: false,
      },
    });

    withEventsDisabled(() => {
      ensureRootBlock(opts.taskName || '未命名任务');
    });

    attachListeners();

    if (resizeObserver) {
      try { resizeObserver.disconnect(); } catch (_) {}
    }
    if (typeof ResizeObserver === 'function') {
      resizeObserver = new ResizeObserver(() => resize());
      resizeObserver.observe(containerEl);
    }
    return workspace;
  }

  function resize() {
    if (!workspace || !global.Blockly) return;
    try {
      global.Blockly.svgResize(workspace);
    } catch (_) {}
  }

  function markDirty() {
    isDirty = true;
    if (typeof callbacks.onDirty === 'function') {
      callbacks.onDirty();
    }
  }

  function setClean() {
    isDirty = false;
  }

  function hasUnsavedChanges() {
    return isDirty;
  }

  function setTaskName(name) {
    if (!workspace) return;
    withEventsDisabled(() => {
      const root = ensureRootBlock(name || '未命名任务');
      if (root) root.setFieldValue(String(name || '未命名任务'), 'TASK_NAME');
    });
  }

  function getTaskName() {
    if (!workspace) return '';
    const roots = workspace.getBlocksByType('rm_task_root', false);
    if (!roots.length) return '';
    return String(roots[0].getFieldValue('TASK_NAME') || '').trim();
  }

  function createBlock(type, id) {
    const useId = id && !workspace.getBlockById(id) ? String(id) : genId(type.replace(/^rm_/, ''));
    const b = workspace.newBlock(type, useId);
    b.initSvg();
    return b;
  }

  function appendToTail(parentBlock, inputName, tailRef, childBlock) {
    if (!childBlock) return tailRef;
    if (!tailRef) {
      const conn = parentBlock.getInput(inputName) && parentBlock.getInput(inputName).connection;
      if (conn && childBlock.previousConnection) conn.connect(childBlock.previousConnection);
    } else if (tailRef.nextConnection && childBlock.previousConnection) {
      tailRef.nextConnection.connect(childBlock.previousConnection);
    }
    return childBlock;
  }

  function makeToolBlockForStep(step, desiredId) {
    const tool = step.tool || 'any';
    const act = step.tool_action || 'none';
    const p = step.tool_params || {};

    if (step.kind === 'dwell' || act === 'wait') {
      const b = createBlock('rm_dwell', desiredId);
      const sec = Number.isFinite(Number(p.wait_s)) ? Number(p.wait_s) : (Number.isFinite(Number(step.dwell_s)) ? Number(step.dwell_s) : 1.0);
      b.setFieldValue(Math.max(0, Math.min(60, sec)), 'SECONDS');
      return b;
    }
    if (step.kind === 'tool_change' || step.task === 'change_tool' || act === 'mount_auto' || act === 'unmount') {
      const b = createBlock('rm_tool_change', desiredId);
      let tid = p.tool_profile || (act === 'unmount' ? 'empty_quicklink' : (tool === 'any' ? 'auto' : tool));
      if (!TOOL_LABELS[tid]) tid = 'auto';
      b.setFieldValue(tid, 'TOOL_ID');
      return b;
    }
    if (tool === 'suction_evs01' && ['suck', 'release', 'stop'].includes(act)) {
      const b = createBlock('rm_suction_action', desiredId);
      b.setFieldValue(act, 'ACTION');
      b.setFieldValue(Number.isFinite(Number(p.target_vacuum_pct)) ? Number(p.target_vacuum_pct) : 60, 'TARGET_PCT');
      b.setFieldValue(Number.isFinite(Number(p.min_vacuum_pct)) ? Number(p.min_vacuum_pct) : 30, 'MIN_PCT');
      b.setFieldValue(Number.isFinite(Number(p.timeout_s)) ? Number(p.timeout_s) : 3.0, 'TIMEOUT_S');
      b.setFieldValue(p.wait_done === false ? 'FALSE' : 'TRUE', 'WAIT_DONE');
      return b;
    }
    if (tool === 'gripper_90d' && ['grasp', 'open', 'move', 'close'].includes(act)) {
      const b = createBlock('rm_gripper_action', desiredId);
      b.setFieldValue(act, 'ACTION');
      b.setFieldValue(Number.isFinite(Number(p.force_pct)) ? Number(p.force_pct) : 40, 'FORCE_PCT');
      b.setFieldValue(Number.isFinite(Number(p.speed_pct)) ? Number(p.speed_pct) : 40, 'SPEED_PCT');
      b.setFieldValue(Number.isFinite(Number(p.position_mm)) ? Number(p.position_mm) : 0, 'POS_MM');
      b.setFieldValue(p.wait_done === false ? 'FALSE' : 'TRUE', 'WAIT_DONE');
      return b;
    }
    if (tool === 'screwdriver' && act === 'stop') {
      return createBlock('rm_screwdriver_stop', desiredId);
    }
    if (tool === 'screwdriver') {
      const b = createBlock('rm_screw_hole', desiredId);
      b.setFieldValue(step.name || '孔1', 'NAME');
      const appVal = Number.isFinite(Number(step.approach_offset_mm)) && Number(step.approach_offset_mm) > 0
        ? Number(step.approach_offset_mm)
        : (Number.isFinite(Number(p.approach_offset_mm)) ? Number(p.approach_offset_mm) : 50);
      b.setFieldValue(Math.max(10, Math.min(200, appVal)), 'APPROACH_MM');
      b.setFieldValue(Number.isFinite(Number(p.torque_timeout_s)) ? Number(p.torque_timeout_s) : 8, 'TORQUE_TIMEOUT_S');
      b.setFieldValue(p.stop_after ? 'TRUE' : 'FALSE', 'STOP_AFTER');
      return b;
    }
    return null;
  }

  function buildFromStepsInternal(steps, sessionName) {
    workspace.clear();
    poseMap = Object.create(null);
    activeHighlightId = null;
    const root = ensureRootBlock(sessionName || '未命名任务');
    const list = Array.isArray(steps) ? steps : [];

    let rootTail = null;
    let activeGuard = null;
    let guardTail = null;
    let guardKey = '';

    for (let i = 0; i < list.length; i++) {
      const st = list[i] || {};
      const hold = st.hold_monitor || 'none';
      const onFail = st.on_fail || 'pause';
      const wantsGuard = hold === 'suction_attached' || hold === 'gripper_grasped';
      const key = wantsGuard ? `${hold}|${onFail}` : '';

      if (key !== guardKey) {
        activeGuard = null;
        guardTail = null;
        guardKey = key;
        if (wantsGuard) {
          activeGuard = createBlock('rm_hold_guard', genId('guard'));
          activeGuard.setFieldValue(hold, 'MONITOR');
          activeGuard.setFieldValue(
            ['pause', 'continue', 'return_start_abort'].includes(onFail) ? onFail : 'pause',
            'ON_FAIL'
          );
          rootTail = appendToTail(root, 'STEPS', rootTail, activeGuard);
        }
      }

      const emit = (blk) => {
        if (!blk) return;
        if (activeGuard) {
          guardTail = appendToTail(activeGuard, 'DO', guardTail, blk);
        } else {
          rootTail = appendToTail(root, 'STEPS', rootTail, blk);
        }
      };

      const hasPose = st.has_pose !== false && (
        (Array.isArray(st.joints_rad) && st.joints_rad.length === 6) ||
        (Array.isArray(st.q) && st.q.length === 6)
      );
      const posePayload = hasPose
        ? {
            joints_rad: Array.isArray(st.joints_rad) ? st.joints_rad : st.q,
            joints_deg: st.joints_deg,
            tcp_mm: st.tcp_mm,
            quat: st.quat,
            tool_snapshot: st.tool_snapshot,
            role: st.role || 'checkpoint',
            tool: st.tool || 'any',
            task: st.task || 'none',
            has_pose: true,
          }
        : null;

      if (st.skill === 'screwdriver_stop' || (st.tool === 'screwdriver' && st.tool_action === 'stop' && !hasPose)) {
        const b = createBlock('rm_screwdriver_stop', st.id || genId('sstop'));
        emit(b);
        continue;
      }
      const isToolChangeStep = st.kind === 'tool_change' || st.task === 'change_tool' || st.tool_action === 'mount_auto' || st.tool_action === 'unmount';
      if (!isToolChangeStep && (st.kind === 'screw_hole' || st.skill === 'screw_hole' || st.placeholder === true || (st.task === 'screw' && (!st.tool_action || st.tool_action === 'none')))) {
        const tp = st.tool_params || {};
        const b = createBlock('rm_screw_hole', st.id || genId('screw'));
        b.setFieldValue(st.name || `孔${i + 1}`, 'NAME');
        const appVal = Number.isFinite(Number(st.approach_offset_mm)) && Number(st.approach_offset_mm) > 0
          ? Number(st.approach_offset_mm)
          : (Number.isFinite(Number(tp.approach_offset_mm)) ? Number(tp.approach_offset_mm) : 50);
        b.setFieldValue(Math.max(10, Math.min(200, appVal)), 'APPROACH_MM');
        b.setFieldValue(Number.isFinite(Number(tp.torque_timeout_s)) ? Number(tp.torque_timeout_s) : 8, 'TORQUE_TIMEOUT_S');
        b.setFieldValue(tp.stop_after ? 'TRUE' : 'FALSE', 'STOP_AFTER');
        if (posePayload) setBlockPoseInternal(b, posePayload);
        emit(b);
        continue;
      }

      if (hasPose) {
        const moveBlk = createBlock('rm_move_pose', st.id || genId('cp'));
        moveBlk.setFieldValue(st.name || (st.role === 'end' ? '终点' : `CP${i + 1}`), 'NAME');
        moveBlk.setFieldValue(st.motion_type === 'linear_scurve' ? 'linear_scurve' : 'joint_scurve', 'MOTION');
        const stopAt = st.stop_at_point !== undefined ? !!st.stop_at_point : (st.role === 'end' || (st.tool_action && st.tool_action !== 'none'));
        moveBlk.setFieldValue(stopAt ? 'TRUE' : 'FALSE', 'STOP_AT');
        setBlockPoseInternal(moveBlk, posePayload);
        emit(moveBlk);

        if (st.tool_action && st.tool_action !== 'none' && st.tool_action !== 'wait') {
          const tb = makeToolBlockForStep(st, `${moveBlk.id}_act`);
          if (tb) emit(tb);
        }
        const dwellVal = Number(st.dwell_s);
        if (Number.isFinite(dwellVal) && dwellVal > 0) {
          const db = createBlock('rm_dwell', `${moveBlk.id}_dwell`);
          db.setFieldValue(Math.max(0, Math.min(60, dwellVal)), 'SECONDS');
          emit(db);
        }
      } else {
        const tb = makeToolBlockForStep(st, st.id || genId('act'));
        if (tb) {
          emit(tb);
        } else if (Number.isFinite(Number(st.dwell_s)) && Number(st.dwell_s) > 0) {
          const db = createBlock('rm_dwell', st.id || genId('dwell'));
          db.setFieldValue(Math.max(0, Math.min(60, Number(st.dwell_s))), 'SECONDS');
          emit(db);
        }
      }
    }

    workspace.render();
    resize();
  }

  function loadBlocklyState(stateObj, sessionName) {
    if (!workspace || !stateObj || typeof stateObj !== 'object') return false;
    const B = global.Blockly;
    return withEventsDisabled(() => {
      try {
        workspace.clear();
        poseMap = Object.create(null);
        activeHighlightId = null;
        B.serialization.workspaces.load(stateObj, workspace);
        ensureRootBlock(sessionName);
        syncPoseMapFromWorkspace();
        workspace.render();
        resize();
        isDirty = false;
        notifySelection(null);
        return true;
      } catch (e) {
        console.error('loadBlocklyState failed:', e);
        return false;
      }
    });
  }

  function loadFromSteps(steps, blocklyState, sessionName) {
    if (!workspace) return;
    withEventsDisabled(() => {
      if (blocklyState && typeof blocklyState === 'object' && blocklyState.blocks) {
        const ok = loadBlocklyState(blocklyState, sessionName);
        if (ok) return;
      }
      buildFromStepsInternal(steps, sessionName);
      isDirty = false;
      notifySelection(null);
    });
  }

  function clearWorkspace(sessionName) {
    if (!workspace) return;
    withEventsDisabled(() => {
      workspace.clear();
      poseMap = Object.create(null);
      activeHighlightId = null;
      ensureRootBlock(sessionName || '未命名任务');
      workspace.render();
      resize();
      isDirty = false;
      notifySelection(null);
    });
  }

  function exportToSteps() {
    if (!workspace) return [];
    const roots = workspace.getBlocksByType('rm_task_root', false);
    if (!roots.length) return [];
    const out = [];

    function walk(block, guardCtx) {
      let cur = block;
      while (cur) {
        const hold = guardCtx ? guardCtx.hold_monitor : 'none';
        const onFail = guardCtx ? guardCtx.on_fail : 'pause';

        if (cur.type === 'rm_hold_guard') {
          const inner = cur.getInputTargetBlock('DO');
          walk(inner, {
            hold_monitor: String(cur.getFieldValue('MONITOR') || 'suction_attached'),
            on_fail: String(cur.getFieldValue('ON_FAIL') || 'pause'),
          });
        } else if (cur.type === 'rm_move_pose') {
          const pose = getBlockPoseInternal(cur);
          const hasPose = !!(pose && Array.isArray(pose.joints_rad) && pose.joints_rad.length === 6);
          const name = String(cur.getFieldValue('NAME') || `CP${out.length + 1}`).trim() || `CP${out.length + 1}`;
          const step = {
            id: cur.id,
            name,
            kind: 'move',
            role: (pose && pose.role === 'end') ? 'end' : 'checkpoint',
            has_pose: hasPose,
            motion_type: String(cur.getFieldValue('MOTION') || 'joint_scurve'),
            stop_at_point: cur.getFieldValue('STOP_AT') === 'TRUE',
            tool: (pose && pose.tool) || 'any',
            tool_action: 'none',
            tool_params: {},
            hold_monitor: hold,
            on_fail: onFail,
            dwell_s: 0.0,
            task: (pose && pose.task) || 'none',
          };
          if (hasPose) {
            step.joints_rad = pose.joints_rad.slice();
            if (Array.isArray(pose.joints_deg)) step.joints_deg = pose.joints_deg.slice();
            if (Array.isArray(pose.tcp_mm)) step.tcp_mm = pose.tcp_mm.slice();
            if (Array.isArray(pose.quat)) step.quat = pose.quat.slice();
            if (pose.tool_snapshot) step.tool_snapshot = JSON.parse(JSON.stringify(pose.tool_snapshot));
          }
          out.push(step);
        } else if (cur.type === 'rm_suction_action') {
          const act = String(cur.getFieldValue('ACTION') || 'suck');
          const tgt = Number(cur.getFieldValue('TARGET_PCT'));
          const minP = Number(cur.getFieldValue('MIN_PCT'));
          const toS = Number(cur.getFieldValue('TIMEOUT_S'));
          const wd = cur.getFieldValue('WAIT_DONE') === 'TRUE';
          const actLabel = act === 'suck' ? '吸取' : (act === 'release' ? '吹放' : '停泵');
          out.push({
            id: cur.id,
            name: `吸盘·${actLabel}`,
            kind: 'tool',
            role: 'action',
            has_pose: false,
            motion_type: 'joint_scurve',
            stop_at_point: true,
            tool: 'suction_evs01',
            tool_action: act,
            tool_params: {
              target_vacuum_pct: Number.isFinite(tgt) ? Math.round(tgt) : 60,
              min_vacuum_pct: Number.isFinite(minP) ? Math.round(minP) : 30,
              timeout_s: Number.isFinite(toS) ? toS : 3.0,
              wait_done: wd,
            },
            hold_monitor: hold,
            on_fail: onFail,
            dwell_s: 0.0,
            task: act === 'suck' ? 'pick' : (act === 'release' ? 'place' : 'none'),
          });
        } else if (cur.type === 'rm_gripper_action') {
          const act = String(cur.getFieldValue('ACTION') || 'grasp');
          const frc = Number(cur.getFieldValue('FORCE_PCT'));
          const spd = Number(cur.getFieldValue('SPEED_PCT'));
          const pos = Number(cur.getFieldValue('POS_MM'));
          const wd = cur.getFieldValue('WAIT_DONE') === 'TRUE';
          const actLabel = act === 'grasp' ? '力控抓' : (act === 'open' ? '张开' : (act === 'move' ? `移至${pos}mm` : '闭合'));
          out.push({
            id: cur.id,
            name: `夹爪·${actLabel}`,
            kind: 'tool',
            role: 'action',
            has_pose: false,
            motion_type: 'joint_scurve',
            stop_at_point: true,
            tool: 'gripper_90d',
            tool_action: act,
            tool_params: {
              force_pct: Number.isFinite(frc) ? Math.round(frc) : 40,
              speed_pct: Number.isFinite(spd) ? Math.round(spd) : 40,
              position_mm: Number.isFinite(pos) ? pos : 0,
              wait_done: wd,
            },
            hold_monitor: hold,
            on_fail: onFail,
            dwell_s: 0.0,
            task: act === 'grasp' ? 'pick' : (act === 'open' ? 'place' : 'none'),
          });
        } else if (cur.type === 'rm_dwell') {
          const sec = Number(cur.getFieldValue('SECONDS'));
          const cleanSec = Number.isFinite(sec) ? Math.max(0, sec) : 1.0;
          out.push({
            id: cur.id,
            name: `停顿 ${cleanSec.toFixed(1)}s`,
            kind: 'dwell',
            role: 'action',
            has_pose: false,
            motion_type: 'joint_scurve',
            stop_at_point: true,
            tool: 'any',
            tool_action: 'wait',
            tool_params: { wait_s: cleanSec },
            hold_monitor: hold,
            on_fail: onFail,
            dwell_s: cleanSec,
            task: 'wait',
          });
        } else if (cur.type === 'rm_tool_change') {
          const tid = String(cur.getFieldValue('TOOL_ID') || 'auto');
          const lbl = TOOL_LABELS[tid] || tid;
          out.push({
            id: cur.id,
            name: `切换工具·${lbl}`,
            kind: 'tool_change',
            skill: 'tool_change',
            role: 'action',
            has_pose: false,
            motion_type: 'joint_scurve',
            stop_at_point: true,
            tool: tid === 'auto' ? 'any' : tid,
            tool_action: tid === 'empty_quicklink' ? 'unmount' : 'mount_auto',
            tool_params: { tool_profile: tid },
            hold_monitor: hold,
            on_fail: onFail,
            dwell_s: 0.0,
            task: 'change_tool',
          });
        } else if (cur.type === 'rm_screw_hole' || cur.type === 'rm_screw_placeholder') {
          const pose = getBlockPoseInternal(cur);
          const hasPose = !!(pose && Array.isArray(pose.joints_rad) && pose.joints_rad.length === 6);
          const name = String(cur.getFieldValue('NAME') || '孔1').trim() || '孔1';
          const appRaw = cur.type === 'rm_screw_hole' ? Number(cur.getFieldValue('APPROACH_MM')) : 50;
          const toRaw = cur.type === 'rm_screw_hole' ? Number(cur.getFieldValue('TORQUE_TIMEOUT_S')) : 8;
          const stopAfter = cur.type === 'rm_screw_hole' ? (cur.getFieldValue('STOP_AFTER') === 'TRUE') : false;
          const appMm = Number.isFinite(appRaw) ? Math.max(10, Math.min(200, appRaw)) : 50;
          const torqueTo = Number.isFinite(toRaw) ? Math.max(1, Math.min(60, toRaw)) : 8;
          const step = {
            id: cur.id,
            name,
            kind: 'screw_hole',
            skill: 'screw_hole',
            role: 'checkpoint',
            has_pose: hasPose,
            motion_type: 'linear_scurve',
            stop_at_point: true,
            approach_offset_mm: appMm,
            tool: 'screwdriver',
            tool_action: 'next',
            tool_params: {
              approach_offset_mm: appMm,
              torque_timeout_s: torqueTo,
              stop_after: stopAfter,
            },
            hold_monitor: 'none',
            on_fail: onFail,
            dwell_s: 0.0,
            task: 'screw',
          };
          if (hasPose) {
            step.joints_rad = pose.joints_rad.slice();
            if (Array.isArray(pose.joints_deg)) step.joints_deg = pose.joints_deg.slice();
            if (Array.isArray(pose.tcp_mm)) step.tcp_mm = pose.tcp_mm.slice();
            if (Array.isArray(pose.quat)) step.quat = pose.quat.slice();
            if (pose.tool_snapshot) step.tool_snapshot = JSON.parse(JSON.stringify(pose.tool_snapshot));
          }
          out.push(step);
        } else if (cur.type === 'rm_screwdriver_stop') {
          out.push({
            id: cur.id,
            name: '螺丝刀·安全停止',
            kind: 'tool',
            skill: 'screwdriver_stop',
            role: 'action',
            has_pose: false,
            motion_type: 'joint_scurve',
            stop_at_point: true,
            tool: 'screwdriver',
            tool_action: 'stop',
            tool_params: {},
            hold_monitor: 'none',
            on_fail: onFail,
            dwell_s: 0.0,
            task: 'screw',
          });
        }

        cur = cur.getNextBlock();
      }
    }

    const first = roots[0].getInputTargetBlock('STEPS');
    walk(first, null);
    return out;
  }

  function findChainTail(firstBlock) {
    let cur = firstBlock;
    while (cur && cur.getNextBlock()) {
      cur = cur.getNextBlock();
    }
    return cur;
  }

  function appendPoseStep(stepData) {
    if (!workspace) return null;
    let newBlk = null;
    withEventsDisabled(() => {
      const root = ensureRootBlock();
      const existingSteps = exportToSteps();
      const poseCount = existingSteps.filter((s) => s.kind === 'move').length;
      const name = (stepData && stepData.name) || `CP${poseCount + 1}`;
      newBlk = createBlock('rm_move_pose', stepData && stepData.id ? stepData.id : genId('cp'));
      newBlk.setFieldValue(name, 'NAME');
      newBlk.setFieldValue((stepData && stepData.motion_type === 'linear_scurve') ? 'linear_scurve' : 'joint_scurve', 'MOTION');
      newBlk.setFieldValue((stepData && stepData.stop_at_point === false) ? 'FALSE' : 'TRUE', 'STOP_AT');
      setBlockPoseInternal(newBlk, stepData);

      const first = root.getInputTargetBlock('STEPS');
      if (!first) {
        root.getInput('STEPS').connection.connect(newBlk.previousConnection);
      } else {
        const tail = findChainTail(first);
        tail.nextConnection.connect(newBlk.previousConnection);
      }
      newBlk.render();
      workspace.render();
      try {
        newBlk.select();
        workspace.centerOnBlock(newBlk.id);
      } catch (_) {}
      notifySelection(newBlk.id);
    });
    markDirty();
    if (typeof callbacks.onStepsChange === 'function') {
      callbacks.onStepsChange(exportToSteps());
    }
    return newBlk ? newBlk.id : null;
  }

  function updateBlockPose(blockId, poseData) {
    if (!workspace || !blockId) return false;
    const b = workspace.getBlockById(blockId);
    if (!b || (b.type !== 'rm_move_pose' && b.type !== 'rm_screw_hole' && b.type !== 'rm_screw_placeholder')) return false;
    withEventsDisabled(() => {
      setBlockPoseInternal(b, poseData);
      b.render();
      workspace.render();
    });
    notifySelection(b.id);
    markDirty();
    if (typeof callbacks.onStepsChange === 'function') {
      callbacks.onStepsChange(exportToSteps());
    }
    return true;
  }

  function highlightStep(stepId) {
    if (!workspace) return;
    if (activeHighlightId === stepId) return;
    if (activeHighlightId) {
      const oldBlk = workspace.getBlockById(activeHighlightId);
      const oldRoot = oldBlk && oldBlk.getSvgRoot ? oldBlk.getSvgRoot() : null;
      if (oldRoot) oldRoot.classList.remove('rm-block-active');
    }
    activeHighlightId = null;
    if (!stepId) return;
    const blk = workspace.getBlockById(stepId);
    if (!blk) return;
    const svgRoot = blk.getSvgRoot ? blk.getSvgRoot() : null;
    if (svgRoot) {
      svgRoot.classList.add('rm-block-active');
      activeHighlightId = stepId;
      try {
        workspace.centerOnBlock(stepId);
      } catch (_) {}
    }
  }

  function getSelectedBlockId() {
    return lastSelectedId;
  }

  function getPoseData(blockId) {
    if (!workspace || !blockId) return null;
    const b = workspace.getBlockById(blockId);
    if (!b) return null;
    const p = getBlockPoseInternal(b);
    return p ? clonePoseData(p) : null;
  }

  function focusBlock(blockId) {
    if (!workspace || !blockId) return false;
    const b = workspace.getBlockById(blockId);
    if (!b) return false;
    try {
      b.select();
      workspace.centerOnBlock(blockId);
    } catch (_) {}
    notifySelection(blockId);
    return true;
  }

  function deleteBlockById(blockId) {
    if (!workspace || !blockId) return false;
    const b = workspace.getBlockById(blockId);
    if (!b || !b.isDeletable()) return false;
    b.dispose(true);
    delete poseMap[blockId];
    if (lastSelectedId === blockId) notifySelection(null);
    markDirty();
    if (typeof callbacks.onStepsChange === 'function') {
      callbacks.onStepsChange(exportToSteps());
    }
    return true;
  }

  function serializeState() {
    if (!workspace || !global.Blockly) return null;
    try {
      // Ensure every pose block's .data is synced before serializing
      const blocks = workspace.getAllBlocks(false);
      for (const b of blocks) {
        if (poseMap[b.id]) {
          b.data = JSON.stringify(poseMap[b.id]);
        }
      }
      return global.Blockly.serialization.workspaces.save(workspace);
    } catch (e) {
      console.error('serializeState failed:', e);
      return null;
    }
  }

  function getBlockCount() {
    if (!workspace) return 0;
    return workspace.getAllBlocks(false).filter((b) => b.type !== 'rm_task_root').length;
  }

  global.RMBlockly = {
    init,
    loadFromSteps,
    exportToSteps,
    appendPoseStep,
    highlightStep,
    getSelectedBlockId,
    getSelectedStepMeta,
    updateBlockPose,
    markDirty,
    resize,
    serializeState,
    loadBlocklyState,
    getPoseData,
    clearWorkspace,
    setTaskName,
    getTaskName,
    getBlockCount,
    focusBlock,
    deleteBlockById,
    hasUnsavedChanges,
    setClean,
  };
})(window);
