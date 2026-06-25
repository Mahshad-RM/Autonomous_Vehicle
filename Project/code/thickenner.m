function thicker = thickenner(BW, N)
    BBW = BW;
    for i = N+1 : size(BW,1)-N
        for j = N+1 : size(BW,2)-N
            if BW(i,j) == 0
                for m = 0 : 2*N
                    for n = 0 : 2*N
                        BBW(i+m-N,j+n-N) = 0;
                    end
                end
            end
        end
    end
    thicker = BBW;
    % 
    %  se = strel('square', 2*N+1); % Structuring element
    % thicker = imdilate(BW, se); % Dilate the image
end