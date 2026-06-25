function PathXY = path2XY(Map, path)
    PathXY = zeros(length(path),2);
    for i = 1 : length(path)
        [PathXY(i,1), PathXY(i,2)] = ind2mat(size(Map), path(i));
    end

