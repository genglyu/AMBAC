import { clamp, phase, draw3, g } from './studio.js'
import {
  tx,
  tag,
  small,
  line,
  stage,
  ink,
  dial,
  title,
  readout,
  paper,
  teal,
  orange,
  pale,
  mute,
  blue,
  rule,
} from './draw.js'
import { clock, val, caption } from './ground.js'
export const ending = {
  boundaries({ t, u, m }) {
    stage(t, { focus: 530, grid: true, stars: 0.3 })
    const ell = m.oggo,
      opts = {
        axis: [1, 0.53, 0.37],
        x: 534,
        y: 546,
        turn: u * 2.2 - 1.13,
        target: [0, 0, -0.8],
        span: 27,
      }
    const a = ell.pose('still', '', 0, { mechanics: true })
    draw3(a.object, opts)
    const cut = phase(u, 0.066, 0.35)
    if (cut) {
      g.save()
      g.beginPath()
      g.rect(53, 208, 980 * cut, 648)
      g.clip()
      stage(t, { focus: 530, grid: true, stars: 0.3 })
      draw3(ell.pose().object, opts)
      g.restore()
      if (cut < 1) line([53 + 980 * cut, 261], [53 + 980 * cut, 813], teal, 2)
    }
    title('这些数字能说明什么？')
    caption(527, 882, cut < 0.5 ? '食人魔    /    动力学代理' : '食人魔    /    测绘参考', teal)
    const items = [
      ['已知条件', '设定尺寸、总质量、总推力参考值', 0],
      ['建模假设', '质量分布、各关节额度和单阀推力', 0.142],
      ['等效耗剂', '按 2,000 秒比冲换算标量总冲量', 0.48],
      ['模型边界', '每段内各刚体的质量与惯量固定', 0.642],
      ['还需验证', '材料强度、热管理和乘员承受能力', 0.79],
    ]
    for (const [j, [head, body, at]] of items.entries()) {
      const x = 1098,
        y = 264 + j * 141,
        on = clamp((u - at) * 15 + 0.055)
      ink(0.24 + 0.76 * on, () => {
        const c = j === 0 ? teal : j <= 2 ? blue : orange
        line([x - 25, y - 26], [x - 25, y + 5], c, 5)
        tx(head, x, y, 33, c, 650)
        small(body, x, y + 53, 31, paper)
      })
    }
  },
  close({ t, u, m }) {
    stage(t, { focus: 1310 })
    const finish = phase(u, 0.7, 0.79)
    const s = clock(u, [
      [0, 0],
      [0.35, 1.28],
      [0.455, 1.28],
      [1, 1.28],
    ])
    const a = m.rx78.pose('study', 'dry', s)
    const opts = {
      axis: [1, -0.49, 0.18],
      x: 1366,
      y: 533,
      turn: 0.08 + 0.95 * phase(u, 0.42, 1),
      span: 24.6,
      target: [0, 0, -1],
      roll: 0.07 * u,
    }
    dial(1358, 536, 429, t * 0.018, 0.35)
    draw3(a.object, opts)
    tag('AMBAC    /    结论', 99, 163, teal, 26)
    tx('可以转身，', 94, 336, 84, paper, 750)
    tx('也可以停稳。', 94, 448, 84, paper, 750)
    ink(1 - finish, () => {
      line([100, 520], [782, 520], rule)
      tx(
        u < 0.43 ? '初始总角动量为零，关节还有活动余量。' : '改变总动量需要外界或分离部件参与。',
        101,
        600,
        33,
        pale,
        470,
      )
      readout('剩余转角', Math.abs(val(a, 'error')).toFixed(2), '°', 102, 714, teal, 65)
      readout('机身角速率', Math.abs(val(a, 'spin')).toFixed(2), '°/s', 512, 714, teal, 65)
      small('高达   /   三轴转身 30°   /   喷口关闭', 102, 914, 29, pale)
    })
    ink(finish, () => {
      tx('哪种动作更合适，', 99, 612, 44, pale, 510)
      tx('还要看下一秒的任务。', 99, 693, 50, teal, 650)
      line([102, 862], [790, 862], rule)
      small('用时     /     推进剂     /     峰值负荷     /     关节正功', 102, 923, 28, pale)
    })
  },
  credits({ t }) {
    stage(t, { focus: 1549, stars: 0.65 })
    tag('AMBAC    /    多刚体仿真研究', 104, 170, teal, 27)
    tx('太空中，怎样转身？', 96, 319, 86, paper, 740)
    line([102, 396], [1816, 396], rule, 2)
    const items = [
      ['随片研究报告', '五种机体   /   三种重力环境   /   四项优化目标'],
      ['仿真与回放', 'MuJoCo    ·    Python    ·    Three.js'],
      ['外观与旁白', '用户提供的机体与装备模型    ·    中文合成语音 Kokoro'],
      ['剪辑与字幕', 'Shotcut    ·    MLT    ·    FFmpeg    ·    外挂中文字幕'],
    ]
    items.forEach(([key, b], j) => {
      const y = 496 + j * 85
      small(key, 106, y, 30, mute)
      tx(b, 504, y, 35, paper, 520)
    })
    line([102, 835], [1816, 835], rule, 2)
    small(
      '原作与机体设计归原权利人所有。本研究独立完成，参数来源与复现步骤见随片报告。',
      104,
      909,
      26,
      pale,
    )
  },
}
