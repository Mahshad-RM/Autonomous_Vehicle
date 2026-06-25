clear
clc
M = readcell('testpoint.txt');
Matrix = zeros(length(M),3);
for i = 1 : length(M)
    Matrix(i,1:2) = [M{i,1} M{i,2}];
    Matrix(i,3) = str2num(string(M{i,3}));
end
