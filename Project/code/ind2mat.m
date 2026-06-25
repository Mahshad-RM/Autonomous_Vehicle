function [dr_i, dr_j] = ind2mat(matrix_size, linear_index)
    num_cols = matrix_size(2);
    dr_i=0;
    dr_j=linear_index;
    while num_cols<dr_j
        dr_i=dr_i+1;
        dr_j=dr_j-num_cols;
    end
    dr_i=(dr_i)+1;
end