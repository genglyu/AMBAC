// Both renderers consume the same time sample. Never recreate a trajectory,
// move its clock or call a camera preset when switching the visible geometry.
export function bindDisplay(group, render) {
  const buttons = [...group.querySelectorAll('[data-look]')];
  function choose(value) {
    if (!['paint', 'blocks'].includes(value)) return;
    for (const button of buttons) {
      button.setAttribute('aria-pressed', String(button.dataset.look === value));
    }
    render(value);
  }
  for (const button of buttons) button.onclick = () => choose(button.dataset.look);
  group.addEventListener('keydown', (e) => {
    if (!['ArrowLeft', 'ArrowRight'].includes(e.key)) return;
    e.preventDefault();
    e.stopPropagation();
    const button = buttons[e.key === 'ArrowRight' ? 1 : 0];
    button.focus();
    choose(button.dataset.look);
  });
  return choose;
}
