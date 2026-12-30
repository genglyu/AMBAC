// A small decision model may request one extra rehearsal. It cannot authorise
// nominal-mass control on a changed vehicle. The latter is tested independently.
import { initial, confirm, Challenge, trials } from './response.js'

export const fleet = ['rx78', 'zaku', 'ball', 'zeong', 'oggo']
const conditions = ['light', 'left', 'right', 'supplyL', 'supplyR']
export const threshold = 0.005
export const modelVersion = 'ambac.orbit.review.1'

export function predictors(src, { axis, deadline }, choice, prior, proposal, conventional) {
  if (!choice || !prior || !proposal) throw Error('Expected comparable proposals')
  const direction = axis.map((a) => a / Math.hypot(...axis))
  const delta = choice.com.map((x, i) => x - src.referenceCOM[i])
  const ratio = proposal.impulse_Ns / Math.max(prior.impulse_Ns, 1e-6)
  const input = [
    ...fleet.map((k) => Number(src.name === k)),
    ...conditions.map((k) => Number(choice.kind === k)),
    choice.kg / src.mass,
    choice.mass / src.mass,
    ...delta,
    Math.hypot(...delta),
    ...direction,
    ...direction.map(Math.abs),
    deadline,
    Number(conventional),
    prior.ramp,
    proposal.ramp,
    prior.settled_s / deadline,
    proposal.settled_s / deadline,
    prior.reserve,
    proposal.reserve,
    proposal.reserve - prior.reserve,
    proposal.settled_s - prior.settled_s,
    ratio,
    Math.abs(1 - ratio),
    prior.impulse_Ns / src.mass,
    proposal.impulse_Ns / src.mass,
  ]
  if (!input.every(Number.isFinite)) throw Error('Nonfinite observation')
  return input
}
export function score(tree, x) {
  let node = tree
  while (Array.isArray(node)) {
    const [i, s, a, b] = node
    node = x[i] < s ? a : b
  }
  return node
}
export function rate(model, x) {
  if (model.version !== modelVersion || model.width !== x.length) throw Error('Incompatible model')
  return model.trees.reduce((sum, tree) => sum + model.step * score(tree, x), model.mean)
}

export function review(model, src, request, choice, baseline, proposals) {
  const nominal = proposals.nominal,
    prior = proposals[baseline]
  if (!nominal || choice.kind === 'intact')
    return { why: nominal ? 'unchanged' : 'unavailable', ask: false }
  if (!prior) return { why: 'only', ask: true }
  const x = predictors(src, request, choice, prior, nominal, baseline === 'conventional')
  const predicted = rate(model, x)
  return {
    why: 'comparable',
    predicted,
    ask: predicted >= model.cutoff,
    ratio: nominal.impulse_Ns / Math.max(prior.impulse_Ns, 1e-6),
  }
}

export function choose(baseline, hypotheses, guard, deadline) {
  if (!guard?.within || guard.settled_s > deadline) return baseline
  if (!baseline || guard.impulse_Ns < (1 - threshold) * hypotheses[baseline].impulse_Ns)
    return 'nominal'
  return baseline
}

export class Reviewed extends Challenge {
  // 'audit' obtains the missed counterfactual only for the offline control study.
  constructor(src, request, model, audit = false) {
    super(src, request)
    this.model = model
    this.audit = audit
    this.recheck = null
  }
  advance() {
    const count = this.branches.length
    super.advance()
    if (count === trials.length || this.branches.length !== trials.length) return
    if (this.tick !== 0) throw Error('Selection must precede execution')
    const baseline = this.selection
    const proposals = Object.fromEntries(this.branches.map((b) => [b.key, b.plan.selected]))
    const choice = this.estimate.choice
    const q = review(this.model, this.src, this.request, choice, baseline, proposals)
    const necessary = q.ask || (this.audit && q.why === 'comparable')
    const check = necessary
      ? confirm(this.src, choice, this.goal, initial(this.src, this.sweep), proposals.nominal)
      : null
    this.recheck = { baseline, ...q, check }
    if (q.ask) this.selection = choose(baseline, proposals, check, this.request.deadline)
  }
  report() {
    return { ...super.report(), model: this.model.id, review: this.recheck, audit: this.audit }
  }
}
