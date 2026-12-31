use std::{array::from_fn, ops::Mul};

/// Small row-major matrices for dimensions outside glam's square matrix types.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Matrix<const R: usize, const C: usize>(pub [[f64; C]; R]);

impl<const R: usize, const C: usize> Matrix<R, C> {
    pub fn transpose(&self) -> Matrix<C, R> {
        Matrix(from_fn(|i| from_fn(|j| self.0[j][i])))
    }

    /// Extract a fixed-size block starting at zero-based (row, col).
    pub fn block<const M: usize, const N: usize>(&self, row: usize, col: usize) -> Matrix<M, N> {
        Matrix(from_fn(|i| from_fn(|j| self.0[row + i][col + j])))
    }
}

impl<const R: usize, const C: usize> Mul<[f64; C]> for Matrix<R, C> {
    type Output = [f64; R];

    fn mul(self, x: [f64; C]) -> Self::Output {
        self.0
            .map(|row| row.iter().zip(x).map(|(a, b)| a * b).sum())
    }
}

impl<const R: usize, const C: usize, const K: usize> Mul<Matrix<C, K>> for Matrix<R, C> {
    type Output = Matrix<R, K>;

    fn mul(self, rhs: Matrix<C, K>) -> Self::Output {
        let columns = rhs.transpose();
        Matrix(columns.0.map(|column| self * column)).transpose()
    }
}
