function drawBox3D(center, sizeVec, color, alpha)
% 绘制3D盒子的辅助函数

x = center(1) + sizeVec(1)/2 * [-1, 1, 1, -1, -1, 1, 1, -1];
y = center(2) + sizeVec(2)/2 * [-1, -1, 1, 1, -1, -1, 1, 1];
z = center(3) + sizeVec(3)/2 * [-1, -1, -1, -1, 1, 1, 1, 1];

% 定义6个面的顶点
faces = [1,2,3,4; 5,6,7,8; 1,2,6,5; 2,3,7,6; 3,4,8,7; 4,1,5,8];

% 绘制每个面
for i = 1:size(faces, 1)
    fill3(x(faces(i,:)), y(faces(i,:)), z(faces(i,:)), color, ...
        'FaceAlpha', alpha, 'EdgeColor', 'none', 'HandleVisibility', 'off');
end
end



