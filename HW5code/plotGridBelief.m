function plotGridBelief(coodinatesXOfGrid, coodinatesYOfGrid, pdf)

image(coodinatesXOfGrid,coodinatesYOfGrid,pdf,'CDataMapping','scaled')
colormap (flipud(gray))
colorbar
caxis([0 max(max(pdf))])

ax = gca;
ax.YDir = 'normal';


