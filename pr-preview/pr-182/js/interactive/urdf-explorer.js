// The URDF explorer on the Robot Description page: the part that every visitor loads.
// It only shows the button. three.js, the URDF loader and the robot's files are fetched when the
// reader opens the 3D view (urdf-explorer-view.js). Until then, and if the 3D view can't start,
// the page shows the picture and the table of links.

function prepare(root) {
  const data = JSON.parse(root.querySelector('.ix-data').textContent);
  const find = (selector) => root.querySelector(selector);
  const open = find('.ix-open'), status = find('.ix-status');
  const partCache = new Map();  // Keep successful downloads if the reader retries.
  find('.ix-view3d-start').hidden = false;

  open.addEventListener('click', async () => {
    open.disabled = true;
    status.hidden = false;
    status.textContent = 'Loading the 3D view …';
    try {
      // The address of DiffBot's files, which main.html gives for this page
      const dataUrl = new URL(document.querySelector('meta[name="ix-urdf-explorer"]').content, document.baseURI);
      const { openExplorer } = await import('./urdf-explorer-view.js');
      root.ixView = await openExplorer(root, data, dataUrl, partCache);  // For the tests
      status.hidden = true;
      root.classList.add('ix-is-live');
      // The button is gone now: the keyboard's place moves to the first step
      const firstStep = find('[data-step]');
      firstStep.focus({ preventScroll: true });
      firstStep.scrollIntoView({ block: 'nearest' });
    } catch (error) {
      console.error('The 3D view could not start:', error);
      root.classList.remove('ix-is-live');
      find('.ix-camera').hidden = true;
      find('.ix-explorer').hidden = true;
      open.disabled = false;
      open.focus({ preventScroll: true });
      status.textContent = "The 3D view couldn't start. "
        + 'Try again or open "All DiffBot links" below.';
    }
  });
}

function prepareAll() {
  for (const root of document.querySelectorAll('[data-ix="urdf-explorer"]')) prepare(root);
}

if (document.readyState === 'loading') document.addEventListener('DOMContentLoaded', prepareAll);
else prepareAll();
